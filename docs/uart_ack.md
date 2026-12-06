# 完整练习：命令结果 ACK 与完整帧编码

更新：2026-11-24。前一节命令分发 30 项、既有协议 96 项、MotionApp 108 项通过。uart_ack_demo 已32项PASS/退出0，旧234项保持通过；初始PENDING状态已结束。

## 目标与本次工作范围

目前命令分发只能在 C 调用者处返回 OK、INVALID、REJECTED。上位机需要收到明确的字节应答，才能区分成功处理、请求非法和当前状态不允许。一次实现两个完整函数，再统一检查：

- src/uart_protocol.c 的 uart_protocol_encode_frame：UartFrame -> 线上的字节帧。
- src/uart_command.c 的 uart_command_build_ack：原请求和处理结果 -> ACK 类型的 UartFrame。

头文件、重复入口检查、32 项测试和 CMake 目标均已提供。核心由用户完成；不必改现有六命令分发，不额外调用 motion_app_step。真实 UART 发送、GET_STATUS 遥测和通信计时仍在后续功能。

## 固定的 ACK 报文契约

沿用统一封装：

~~~text
AA 55 | 01 | N | SEQUENCE | COMMAND | PAYLOAD[N] | CRC_LO CRC_HI
~~~

| 字段 | ACK 中的取值 |
| --- | --- |
| N | 2 |
| SEQUENCE | 原请求的 sequence |
| COMMAND | 0x80，即 UART_RESPONSE_ACK |
| PAYLOAD[0] | 原请求的 command |
| PAYLOAD[1] | 线上处理结果码 |
| CRC | 既有算法，覆盖 VERSION 到载荷末尾，低字节先传 |

| C 层结果 | 当前枚举数值 | 固定线上结果码 |
| --- | ---: | ---: |
| UART_COMMAND_RESULT_OK | 1 | 0x00 |
| UART_COMMAND_RESULT_INVALID | 0 | 0x01 |
| UART_COMMAND_RESULT_REJECTED | 2 | 0x02 |

线上结果码已有 UART_ACK_STATUS_* 常量。必须明确映射，不能写成 (uint8_t)result；后续改 C 枚举顺序也不能改变通信契约。

例：sequence=1 的 START 得到 OK，应答共 10 字节：

~~~text
AA 55 01 02 01 80 01 00 EC 71
~~~

其中 payload=01 00 表示“START 已处理”，CRC 数值为 0x71EC。ACK OK 不代表目标已到达、不代表真实硬件已经执行，也不代表数据包不会重发；当前 sequence 仅用于关联请求。

## 函数一：普通帧编码

~~~c
bool uart_protocol_encode_frame(
    const UartFrame *frame,
    uint8_t *data,
    size_t capacity,
    size_t *written);
~~~

frame 是已整理好的普通帧对象；data 是调用方分配的发送缓存；capacity 是该缓存可写容量；written 成功后得到真实帧长。输入对象和两个输出区域必须互不重叠。重复入口已拒绝 NULL、N>32 和 capacity<N+8，失败时尚未写输出。

完整实现顺序：

1. 定义 uint8_t next[UART_PROTOCOL_MAX_FRAME] = {0}，所有准备工作先在局部缓存完成。N 从 frame->payload_length 读取，total_length 已在框架计算。
2. 填 next[0]/[1] 为两个帧头常量，[2] 为版本，[3] 为 N，[4] 为 sequence，[5] 为 command。帧编码只管结构，允许未知 command；不要调用 command_length_valid。
3. 将 frame->payload 的前 N 字节复制到 next+6，可用循环或 memcpy。N=0 时不复制；不能把整个 UartFrame 的内存直接拷走。
4. 定义局部 uint16_t crc，调用 uart_protocol_crc16(next+2, N+4, &crc)。false 时直接返回 false，保持真实 data 和 written。
5. 将低八位保存到 next[6+N]，高八位保存到 next[7+N]。分别使用 crc & 0xFFu、crc >> 8，然后转换为 uint8_t。
6. 全部准备成功后，只复制 total_length 字节到 data；不要复制整个 40 字节缓存。最后 *written=total_length，返回 true。data 中真实帧长之外的原内容必须保持。

使用 memcpy 需要 include <string.h>。size_t 是字节数/数组容量类型；capacity 表示最多可写多少，written 表示本次实际写多少，两者不同。成功时覆盖 written 的旧值；失败时保留旧值，不清零。

## 函数二：构造 ACK 帧对象

~~~c
bool uart_command_build_ack(
    const UartFrame *request,
    UartCommandResult result,
    UartFrame *reply);
~~~

request 是已通过帧结构/CRC 检查的请求，result 是已经执行过一次 uart_command_execute 的返回结果；本函数不重新执行命令。reply 是独立输出对象。入口已拒绝 NULL、输入输出同一对象、请求 N>32，以及对 ACK 再 ACK。

完整实现顺序：

1. 定义局部 uint8_t status，通过 switch(result) 将 OK/INVALID/REJECTED 映射为对应 UART_ACK_STATUS_*；default 返回 false，旧 reply 保持。
2. 定义 UartFrame next = {0}，使未用载荷保持零。设置 next.sequence=request->sequence，next.command=UART_RESPONSE_ACK，next.payload_length=UART_ACK_PAYLOAD_LENGTH。
3. 设置 next.payload[0]=request->command，next.payload[1]=status。这里还没有 CRC，因为 UartFrame 是普通对象，CRC 由帧编码层添加。
4. 所有检查和构造完成后，*reply=next，返回 true。request 不得修改。

不要在此调用 uart_protocol_command_length_valid：未知命令或 START 带一个载荷字节正是需要返回 INVALID 应答的情况；只要原始帧的结构和 CRC 正常，就可以说明它是哪条非法请求。CRC 坏帧没有可靠的序号/命令，本节不为它生成应答。0x80 是响应编号，不能对收到的 ACK 自动再次生成 ACK。

## 完整数据路径与职责

~~~text
请求字节 -> decode_frame / stream_feed
         -> uart_command_execute（仅一次）
         -> uart_command_build_ack
         -> uart_protocol_encode_frame
         -> 应答字节
~~~

接收/执行与发送仍为同一主机测试中的顺序调用。两个新函数都不接触控制周期；正常 START 的 ACK 表示已允许后续周期运行，不能为了“确认”再调用 step。HEARTBEAT/GET_STATUS 的 OK ACK 也不表示已完成计时或状态遥测。

## 一次性验证方法

CLion 重载 CMake，运行 uart_ack_demo。当前32项已通过，显示 Checks: 32, failed: 0 并退出0。初始占位时PENDING/退出2属于历史状态。检查内容：

- 14 项编码检查：START、正负位置、未知编号/载荷内帧头、32 字节最大载荷、精确容量、超长载荷、容量不足/零容量、NULL、N=0 忽略旧载荷；成功保留缓存尾部，失败保留数据和 written。
- 14 项 ACK 检查：三种明确映射、未知/错误长度请求的 INVALID、序号 0/FF、非法结果、结构超长、不能应答 ACK、NULL、输入输出不可同一对象；成功清未用载荷，失败保留旧输出，输入只读。
- 4 项链路检查：位置设置成功、START 成功、重复 START 被拒绝、START 长度非法。它们将实际分发结果编码成固定 ACK 字节，再用已验收解码器核对；拒绝/非法请求检查 MotionApp 保持。

固定黄金帧由独立 Python binascii.crc_hqx(data, 0xFFFF) 生成，并由既有 C 解码器核对 10 条，不仅用待测编码函数和解码函数互相证明。核对向量不等于这 32 项新测试通过。

旧 uart_dispatch_demo 30、uart_protocol_demo 32、uart_stream_demo 21、uart_command_demo 18、uart_position_demo 25 和 motion_app_demo 108 应保持通过。本节完成后再统一检查、更新阶段文档，接下来处理状态快照与 GET_STATUS，随后接有效通信超时。

## 本节验收与下一完整练习

2026-11-24：32项及旧234项C检查通过，无警告。用户采用直接switch填写局部next.payload[1]，与先映射局部status再填写等价；保留其实现。下一完整练习为[状态快照保存与只读查询](motion_status.md)，新36项PENDING。状态线上编码和真实发送仍待后续。
