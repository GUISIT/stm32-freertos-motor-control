# UART 软件协议：第一节，完整帧解码

更新：2026-11-23。完整帧 32、分帧 21、命令长度 18、位置解码 25 项均已通过，共 96 项主机协议检查。当前进入六命令分发，uart_dispatch_demo PENDING/退出 2，30 项待执行。应答、计时和板上通信仍待后续。

## 本节要解决什么

现有 motion_app 接受 C 参数；串口收到的是无边界的字节流。完整路径将是：

~~~text
UART/DMA 提供字节
  -> 流式分帧（已通过本节主机检查）
  -> 完整帧校验与解码（本节）
  -> 命令/参数校验（以后实现，CAN 复用相同语义）
  -> 控制路径调用 motion_app
  -> 应答与状态快照
~~~

本节输入恰好一整帧，不接 UART 外设，不运行控制器，不刷新通信计时。半帧、两帧连在一起都先返回 false；未来流式解析器负责缓存/拆分后再调用本函数。

## 首版帧格式

全部为二进制字节，不是十六进制文本字符。N 表示载荷字节数，允许 0–32，总长度必须恰好 N+8，最大 40 字节。

| 偏移 | 字节数 | 字段 | 规则 |
| --- | ---: | --- | --- |
| 0 | 1 | 帧头 0 | AA |
| 1 | 1 | 帧头 1 | 55 |
| 2 | 1 | 版本 | 01 |
| 3 | 1 | 载荷长度 N | 只计算 PAYLOAD，不含其他字段 |
| 4 | 1 | SEQUENCE | 0–255，后续用于匹配应答 |
| 5 | 1 | COMMAND | 命令编号，本层先保留原字节 |
| 6 | N | PAYLOAD | 原始载荷，允许包含 AA 55 |
| 6+N | 1 | CRC 低字节 | 先传 |
| 7+N | 1 | CRC 高字节 | 后传 |

CRC 多项式为 0x1021、初值 0xFFFF，逐字节先处理最高位，不反射，不做最终异或。覆盖偏移 2 到 5+N，即 VERSION、N、SEQUENCE、COMMAND 和 PAYLOAD；不覆盖帧头和 CRC 自身。两个端点须使用完全相同的覆盖范围和字节序。CRC 用于传输差错检查，不提供身份认证。

这是一套自定义应用帧，不等同于已实现标准工业协议。

## 例子

启动，序号 1，无载荷：

~~~text
AA 55 | 01 | 00 | 01 | 01 | 64 D1
~~~

设置位置，序号 2，载荷演示为有符号整数 +1000 mrad（1 rad）：

~~~text
AA 55 | 01 | 04 | 02 | 03 | E8 03 00 00 | C0 8A
~~~

第二帧共 12 字节；CRC 数值为 0x8AC0，线上按低字节 C0、高字节 8A 排列。E8 03 00 00 是整数 1000 的小端表示，不是字符“1000”。负数 -1000 的演示载荷为 18 FC FF FF。

本节只原样复制载荷，暂不还原整数/转换 rad，也不把命令交给应用执行。位置载荷后续采用四字节有符号整数、小端、单位 mrad；命令层实施范围约束。限制值、应答和状态载荷在对应实现前补齐并验收。

## 命令语义与分层

| 编号 | 命令 | 命令层计划的请求载荷长度 |
| --- | --- | ---: |
| 01 | START | 0 |
| 02 | STOP | 0 |
| 03 | SET_POSITION | 4 |
| 04 | CLEAR_FAULT | 0 |
| 05 | HEARTBEAT | 0 |
| 06 | GET_STATUS | 0 |

完整帧解码器不使用这个表拒绝未知命令，也不把 START 带 4 字节载荷解释为有效操作；它只说明帧结构/CRC 是否正确。后续命令层按表拒绝未知命令、错误命令长度和非法值。只有通过结构与命令参数检查的接收消息，才可能按后续规则计为有效通信；坏帧不能用于保活。

序号目前只保留并在以后应答中回显，不代表去重、自动重发或恰好执行一次。控制状态仍由控制执行路径持有，不能在收字节中断里调用有状态控制器。

状态报文至少覆盖首版约定的目标/反馈位置、速度和请求/实际电压。当前 MotionApp 只保留实际电压；状态接入前需明确保存本拍请求电压的快照，不能为遥测额外调用有状态 PI，也不能用实际电压冒充请求电压。该快照调整尚未实现。

## 文件和接口

- src/uart_protocol.h：帧常量、UartFrame、CRC/完整帧解码声明。
- src/uart_protocol.c：CRC 辅助及用户完成的 uart_protocol_decode_frame，均已通过本节检查。
- tests/uart_protocol_demo.c：CRC 基线、有效帧与拒绝后输出保持的检查。
- CMake 的 uart_protocol_demo：仅链接协议模块，不依赖控制算法、应用、HAL 或 FreeRTOS。

~~~c
bool uart_protocol_decode_frame(const uint8_t *data, size_t length, UartFrame *frame);
~~~

data 是收到的原始字节，length 是实际收到的字节数，frame 是成功后的输出地址。任何失败都返回 false，保持旧 frame；输入缓冲区始终只读。不要把原始字节指针强转成 UartFrame 指针，二者布局不同。

## 你这次的实现顺序

1. 拒绝 data/frame 空指针。确认 length 至少为 8、至多为 40 后再读字段，避免越界。
2. 检查两个帧头和版本。读取偏移 3 的 N，拒绝 N>32。
3. 检查 length 恰好等于 N+8。必须先通过长度检查，才能按 N 读取 CRC 字节。
4. 调用已提供的 uart_protocol_crc16(data+2, N+4, &calculated_crc)。这一步传的是 CRC 变量的地址。
5. 从 data[6+N]、data[7+N] 按低/高字节拼回 received_crc，与计算结果比较。
6. 创建局部 UartFrame next={0}，填写序号、命令、长度；仅复制 N 个载荷字节。全部成功后 *frame=next，返回 true。

可用 memcpy 做受限长度复制，需要包含 string.h。N=0 是合法输入，不要将无载荷帧判为无效。CRC 正确只说明封装检查通过，不能在本函数直接启动电机。

## 怎样运行和验证

在 CLion 中重新加载 CMake，选择 uart_protocol_demo 构建/运行。不需要新增软件或换编译器。

当前完整帧目标已通过 32 项、退出 0。初始占位期曾显示 CRC 5 项 PASS、PENDING/退出 2；该历史状态已结束。入口仍保留有效 START 门槛，防止以后误写为总拒绝时产生虚假完成感。

准备的完整入口共有 32 项断言：CRC 辅助 5 项，解码 27 项。解码覆盖 6 种有效输入及 21 项拒绝检查，包含空指针、0–7 字节、两个坏帧头、版本、超长载荷、长度不匹配/截断/额外字节、错误 CRC、损坏载荷和 CRC 端序错误；拒绝时比较整个旧输出。

本节所有 32 项已 PASS、退出 0。下一练习见 [逐字节接收与分帧](uart_stream.md)；流式目标已通过 21 项；命令长度目标现已通过 18 项。



## 第三节：命令编号和载荷长度

本节用户已完成 src/uart_protocol.c 中的 uart_protocol_command_length_valid。输入是已解出的 UartFrame，返回支持的编号和长度是否匹配；不修改输入，不读取位置数值，不执行命令，不刷新通信时间。NULL 返回 false。

先检查空指针，然后按 frame->command 选择规则：SET_POSITION 要求 payload_length==4；START、STOP、CLEAR_FAULT、HEARTBEAT、GET_STATUS 要求 ==0；default 拒绝未知命令。可以使用 switch。本节 true 不表示参数范围合法、状态允许执行或有效保活。

CLion 选择 uart_command_demo；当前 18 项全部 PASS、退出 0，先前占位阶段 PENDING/退出 2 已结束。例子：START/0 接受，START/4 拒绝，SET_POSITION/4 接受，SET_POSITION/3 拒绝，FF/0 拒绝。

后续再解包四字节小端有符号位置、转换 mrad/rad 并固定范围约束，随后接应用命令与应答。暂不在这一函数调用 motion_app_start 或 PI。

本节验收：命令长度 18 项、流式 21 项、完整帧 32 项通过，无警告。四字节位置仍只被视为载荷，下一小节在实现前固定有符号小端 mrad、转换 rad 及允许范围的契约。


## 第四节：SET_POSITION 的位置参数解码

本节接口：

~~~c
bool uart_protocol_decode_position(
    const UartFrame *frame,
    int32_t max_abs_position_mrad,
    float *target_position_rad);
~~~

- frame：已解出的帧，要求 SET_POSITION 且载荷恰好 4 字节。
- max_abs_position_mrad：正整数范围上限；允许 [-上限,+上限]，含端点。
- target_position_rad：成功后写 rad；失败时旧值必须保留。
- NULL、命令/长度错误、上限<=0 和超限返回 false。输入始终不变。

普通测试上限 10000 mrad 即 ±10 rad，这是测试配置，不是最终应用行程。上限由调用方传入，协议模块不写死。

实现分五步：检查参数和命令/长度；用 uint32_t 按小端拼四字节，移位前先转 uint32_t；按二进制补码还原符号，可用 int64_t 暂存，最高位为 1 时减去 2^32；在整数域检查范围；除以 1000.0f 转换 rad 并最后写输出。

E8 03 00 00 表示 1000 mrad，即 1 rad。18 FC FF FF 拼成无符号数 4294966296，减 4294967296 得 -1000 mrad，即 -1 rad。不要将 payload 指针强转为 int32_t 指针；应显式处理字节序和符号。不要对 INT32_MIN 求 abs；直接用宽整数比较上下界。

CLion 重载 CMake 后运行 uart_position_demo。当前 25 项全部 PASS、退出 0，先前占位 PENDING 状态已结束。范围必须先在整数域检查，再转 float，避免接近大边界时舍入掩盖超限；完整 float 范围不承诺 1 mrad 分辨率。

本节只产出目标位置数值，不调用 motion_app_set_target，也不刷新通信时间。下一层执行路由和应答另行练习。

本节已按限定契约验收。下一完整练习见 [六种命令分发到 MotionApp](uart_commands.md)，由用户一次实现完整函数后统一审查。

## 2026-11-24：分发验收，ACK 契约已定、实现待填

六命令分发 30 项及旧协议 96、MotionApp 108 已通过主机验证。下一练习新增普通帧编码与 ACK 对象构造，详见 [完整 ACK 练习](uart_ack.md)。ACK 命令 0x80，2 字节载荷“原命令/结果码”，回显 sequence；线上 00/01/02 对应 OK/INVALID/REJECTED，不直接使用 C 枚举值。两个核心占位未实现，新 uart_ack_demo 为 PENDING，尚未真实应答或计时。请求/反馈状态以及请求电压快照仍待后续。

## 2026-11-24：ACK与完整帧编码通过主机验收

uart_protocol_encode_frame和uart_command_build_ack已完成32项检查，旧协议/分发/应用234项保持通过，共266项。ACK使用0x80、N=2、回显sequence，显式映射结果；普通帧编码不验证命令业务，CRC覆盖N+4。下一[状态快照练习](motion_status.md)只准备类型和36项，仍PENDING；GET_STATUS当前可得到OK ACK，尚未输出状态帧。

## 2026-11-24：GET_STATUS状态帧契约与练习准备

新增STATUS编号0x81，载荷state/fault/flags+五个binary32小端数值，总23字节，整帧31字节。合法GET_STATUS由新process_request选择STATUS，其余请求按结果返回ACK；0x80/0x81响应不再被应答。新build_status/process_request仍是占位，uart_status_demo40项PENDING；当前不能宣称状态线上编码完成。[完整练习](uart_status.md)。
