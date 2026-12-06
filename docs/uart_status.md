# 完整练习：GET_STATUS 状态报文与统一请求入口

更新：2026-11-24。两个核心函数均已完成，uart_status_demo完整40项及旧302项C回归通过，共342项，构建无警告。以下步骤保留为学习记录，后文PENDING描述属于此前准备阶段；当前已验收。下一完整练习见[有效通信计时](comm_watchdog.md)。

## 完整目标与调用关系

本轮一次完成 uart_command.c 中两个函数：

1. uart_command_build_status：输入GET_STATUS请求和只读MotionStatus，输出普通STATUS帧对象。
2. uart_command_process_request：输入应用、请求和上下文，执行一次命令并选出应答对象。

~~~text
原始请求字节
 -> decode_frame / stream_feed
 -> process_request
      -> execute（只调用一次）
      -> GET_STATUS 且结果 OK：
           get_status -> build_status
      -> 其他结果/命令：
           build_ack
 -> encode_frame
 -> 完整应答字节
~~~

process_request不运行控制周期、不发送串口或更新时间。正常GET_STATUS只返回一帧STATUS，不额外返回OK ACK。错误查询和非法命令返回INVALID ACK；被应用拒绝返回REJECTED ACK。布置的测试已经提供解码/编码外层连接，不需另写上位机或UART代码。

## 协议契约

STATUS命令为0x81，N=23，序号回显原请求，总帧长31。沿用AA55/版本1/现有CRC封装。

| payload下标 | 类型与内容 | 单位 |
| --- | --- | --- |
| 0 | u8 状态：停止00、运行01、故障02 | — |
| 1 | u8 故障：无00、通信01、反馈02、控制03 | — |
| 2 | flags：bit0反馈有效，bit1..7为0 | — |
| 3..6 | binary32 目标位置，小端 | rad |
| 7..10 | binary32 反馈位置，小端 | rad |
| 11..14 | binary32 反馈速度，小端 | rad/s |
| 15..18 | binary32 请求电压，小端 | V |
| 19..22 | binary32 实际电压，小端 | V |

状态/故障宏已提供：UART_STATUS_STATE_* / UART_STATUS_FAULT_*。明确按枚举映射，不直接复制C枚举内存。反馈无效时仍发送上一次有限数值，通过flags说明不可当作当前有效反馈；不改成NaN，也不伪造为零。

0x80 ACK和0x81 STATUS均是响应编号。process_request和ACK构造入口拒绝对响应再生成应答，防止循环。对未知请求编号仍可生成INVALID ACK，不能笼统过滤全部高位编号。

## 浮点编码原理

本协议的五个数值是IEEE754 binary32的位表示，没有乘1000缩放。工程已加编译期格式条件：float与uint32_t同宽、基数2、24位有效数、最大指数128。当前只以Windows主机为验证环境，移植后仍需构建/向量验证。

例如1.0f的位表示为0x3F800000，在线上按00 00 80 3F排列。负0.0f为0x80000000，保留其符号位。

~~~c
float value = 1.0f;
uint32_t bits = 0;
memcpy(&bits, &value, sizeof bits);
~~~

这只是获取位表示。将value强转uint32_t会得到数值1，不是所需的0x3F800000。不要把float指针强转成uint32_t指针解引用，也不要将整个MotionStatus按内存复制上线。

拿到bits后，连续四字节分别来自bits、bits>>8、bits>>16、bits>>24；每项取低八位并转uint8_t。即使payload起始下标3未对齐，也只写字节数组，不进行未对齐的float/uint32_t访问。

可以写一个文件内static小函数将float写到给定4字节位置；也可以用五个float组成局部数组，循环处理，起点为3+4*i。一次完成五个字段，输入snapshot保持只读。

## 函数一：build_status

~~~c
bool uart_command_build_status(
    const UartFrame *request,
    const MotionStatus *snapshot,
    UartFrame *reply);
~~~

| 参数 | 方向 | 内容 |
| --- | --- | --- |
| request | 输入 | 已通过帧检查的GET_STATUS/0，提供sequence |
| snapshot | 输入 | getter生成的独立状态副本 |
| reply | 输出 | 成功后的STATUS普通帧对象 |
| 返回值 | 输出 | 构造是否成功，false保持旧reply |

重复入口和字段检查已提供：NULL/同对象、非GET_STATUS/长度不为0、未知枚举、五字段非有限、FAULT没有原因或非故障却有原因、非运行状态仍有非零电压。

接着一次完成：
1. 定义局部UartFrame next={0}，设置sequence、UART_RESPONSE_STATUS、UART_STATUS_PAYLOAD_LENGTH。
2. 按固定宏把state/fault映射到payload[0]/[1]；不要复制enum对象本身。构造flags到payload[2]，仅bit0可置位。
3. 按表中的起点写五个小端float。可用static辅助函数复用四字节过程。
4. 最后*reply=next，返回true。未用的payload[23..31]保持零。
5. CRC、帧头和版本由已有encode_frame处理，此函数不重复做这些工作。

## 函数二：process_request

~~~c
bool uart_command_process_request(
    MotionApp *app,
    const UartFrame *request,
    const UartCommandContext *context,
    UartFrame *reply);
~~~

输入app须已init；request已通过帧结构/CRC，context只读。输出reply是独立对象。true表示生成了一份应答，命令本身可能INVALID/REJECTED。重复入口已拒绝NULL、同一请求/输出对象、N>32和两个响应编号。

接着一次完成：
1. 调用一次uart_command_execute(app,request,context)，保存UartCommandResult result。不要在if判断和赋值中分别调用两次。
2. 定义局部UartFrame next={0}，暂存要输出的应答。
3. 如果 request->command==GET_STATUS 且 result==OK：
   定义局部MotionStatus snapshot={0}；
   get_status(app,&snapshot)，失败false；
   build_status(request,&snapshot,&next)，失败false。
4. 其他情况调用build_ack(request,result,&next)，失败false。GET_STATUS载荷错误会走这里生成INVALID ACK，不去构造STATUS。
5. 最后*reply=next，返回true。

对查询必须读app已有快照，不从context拿新的反馈、不运行step、不重新累计积分。正常GET_STATUS即使context当前数值非有限，也读取已有保存状态；真实通信健康由后续计时和周期控制流程判断，不在查询入口伪造新采样。

所有对象须独立不重叠，由同一控制执行路径顺序调用；尚未提供跨任务并发发布保证。

## 一次性验证

CLion重载CMake，选择uart_status_demo。当前PENDING/退出2，40项准备但未执行。两个函数完成后应40 PASS/退出0：

- 8项正常状态：初态、运行限压、三种故障、负零位保持、序号00/FF。
- 14项非法快照：枚举、状态故障组合、非运行非零电压、五种NaN位置、正负Inf。
- 6项构造参数/请求拒绝：错误编号/长度、NULL、别名；拒绝保持输出，输入保持。
- 1项STATUS不能被ACK。
- 11项统一入口：初始查询、位置/启动ACK、实际一拍状态、连续20次查询不推进PI、坏长度/未知命令INVALID、两种响应过滤、NULL/别名、故障查询。

正常案例编码后与固定黄金字节完整比较，再交既有解码器核对。19条固定向量由Python struct.pack('<BBBfffff',...)和binascii.crc_hqx独立生成，已由既有C帧解码器核对；这不等于待实现函数已通过。

旧8个C入口合计302项应保持通过。当前未重跑Python动态仿真，应用/算法未改。GET_STATUS完成后，再进入有效通信计时与超时保护练习；真实UART、FreeRTOS和CAN物理层仍在后续。

## 2026-11-24 当前进度：第一函数28项通过，第二函数待写

用户的build_status和浮点辅助函数通过独立的首28项检查。助手仅移动static辅助函数声明到.c、改为显式协议枚举映射并整理注释/空格；浮点编码与最后提交保留。公共头文件只提供跨文件接口，文件内static辅助声明放实现文件。

当前应继续完成process_request。完整uart_status_demo仍PENDING、40项尚未整体运行；第一函数的独立检查不代表完整GET_STATUS链路验收。旧302项C回归通过。[本轮证据](evidence/uart_status_builder_review_20261124.json)。

## 2026-11-24：第二函数与完整链路验收

process_request实现正确，40项完整测试通过，旧302项通过。保留用户分别在STATUS/ACK分支成功提交的写法；两个出口都满足失败保持契约，execute仅执行一次。助手只整理注释/空格，核心token保持。当前不再PENDING；下一练习为通信看门狗，[26项测试与步骤](comm_watchdog.md)尚待实现。
