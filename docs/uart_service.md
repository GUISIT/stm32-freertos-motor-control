# 完整练习：把通信模块接成逐字节服务入口

更新：2026-11-24。服务已完成主机验收，原24项与新增3项共27项通过，旧368项通过，总395项，构建无警告。用户完成init和主体，助手按明确授权补齐保活/编码检查/输出提交并修正反馈来源。以下步骤保留为学习记录，其中PENDING是此前准备阶段，当前服务不再PENDING。

## 两条流程如何相连

```text
收到字节 -> parser -> UartFrame request -> process_request
                                      -> 修改MotionApp目标/状态
                                      -> STATUS或ACK对象
                                      -> encode_frame -> tx_data/written
                                      -> 有效请求刷新watchdog

周期到来 -> 模型反馈 + watchdog健康 -> motion_app_step
                                      -> 位置P -> 限速 -> 速度PI抗饱和
                                      -> 请求电压 -> 限压 -> 模型输入
                                      -> 保存反馈/请求/实际电压
```

通信流程按接收事件触发，控制流程按配置周期触发。无接收字节时仍须执行控制周期并检查通信超时，否则无法及时故障。当前由同一执行路径顺序调用；没有并发发布保证，不在ISR中运行此服务。

## 数据结构与谁持有它

长期保存的对象是service和app；需要跨函数/跨拍保存的状态不得每次重新初始化。

```text
UartService service                  新增，核心待用户实现
  parser: UartStreamParser
    data[40] / used                  未收齐的原始候选字节与已收数量
  watchdog: CommWatchdog
    timeout_ms / last_valid_ms / has_valid_message

MotionApp app                        已实现
  controller: PositionController
    config: PositionControllerConfig 控制参数和dt_s
    speed_integrator: SpeedI
      integral_v                     跨拍累计的I输出，单位V
  state / fault / target_position_rad / voltage_applied_v
  sample: MotionSample               最近保存的反馈、请求电压和反馈有效标志
```

| 临时对象 | 来源 | 去向与含义 |
| --- | --- | --- |
| UartFrame request | stream_feed成功输出 | process_request输入；已脱去帧头/CRC，仍有命令载荷字节 |
| UartCommandContext | 调用方提供反馈和位置上限 | 服务复制一份，用watchdog计算结果替换communication_ok，再传请求处理层 |
| PositionControllerOutput | 一拍控制update | 本拍详细计算结果；MotionApp保存所需字段，不是积分状态本体 |
| MotionStatus snapshot | getter复制MotionApp | 只读状态副本供build_status编码，不运行控制 |
| UartFrame reply | build_ack或build_status | 与request相同的类型，但命令号和payload按响应协议解释 |
| uint8_t tx_data[40] | encode_frame | 完整线上帧字节；written是真实帧长，不是缓冲区容量 |

UartFrame不是完整线上原始缓冲，也不直接保存C浮点目标。SET_POSITION的4个字节要由decode_position按小端有符号mrad解包并转换rad。MotionStatus不是直接memcpy上线的结构体，build_status按协议字段与端序生成payload，encode_frame再加帧头/长度/CRC。

## 完整例子：目标1rad

1. 完整请求中command=0x03，N=4，payload=E8 03 00 00，表示1000mrad=1rad。
2. stream_feed先逐字节保存；收齐且CRC通过才输出request，之前没有命令执行。
3. process_request只执行一次execute，decode_position得到1.0f，motion_app_set_target写app.target_position_rad。
4. 返回ACK表示已接受目标；这一步不改变控制积分或重新计算电压。
5. 通信已保活且应用为STOPPED时，START使其RUNNING，先清积分/请求/实际电压，不在START中执行控制。
6. 下一控制拍：目标1、位置0、速度0，测试参数Kpos=.5、Kp=2、Ki=8、dt=.01，则参考速度.5，P=1V，候选I=.04V，未饱和时请求/实际为1.04V。模型随后推进产生新的反馈；这些是手算示例，不是硬件数据。
7. GET_STATUS读已有缓存，经MotionStatus->STATUS UartFrame->编码字节回传。连查20次也不能把I额外累计20次。

## 新接口的输入输出

`uart_service_init(UartService *service, uint32_t timeout_ms)`：成功复位parser并初始化watchdog；失败保留旧对象。局部UartService next={0}，调用现有reset/init，最后提交。不负责初始化另一个独立的MotionApp。

`uart_service_receive_byte`一次输入一个字节：

| 参数 | 含义 |
| --- | --- |
| service | 长期保存的接收/保活状态，会更新 |
| app | 已初始化的应用，命令可能修改它 |
| byte | 本次收到的一个原始字节 |
| now_ms | 当前uint32毫秒时刻，完整有效帧在最后字节时保活 |
| context | 本次反馈/位置上限，只读；其communication_ok由服务内部查询替换 |
| tx_data | 调用方提供的输出字节缓冲区 |
| tx_capacity | 缓冲区容量，本练习要求至少40 |
| written | 输出的实际完整帧长 |

返回枚举必须比较具体取值，不能当普通bool：ERROR=-1、NO_REPLY=0、REPLY_READY=1；-1在if中也是真。

- NO_REPLY：半帧、坏帧、响应输入，不写tx_data，written置0；这是正常处理结果。
- REPLY_READY：只写真实帧长、尾部保持；调用方才把这些字节交给串口发送。
- ERROR：参数或内部处理错误，保持tx_data/written。已提供入口检查；入口拒绝不消费字节也不执行命令。
- 内部出错可能已经消费帧或执行命令，不承诺应用回滚。要求至少40字节容量，是为了在执行前排除常规容量不足；不会为此重试execute。

## receive_byte一次完成的步骤

重复参数保护已经代写，不必再实现。

1. 局部UartFrame request={0}，调用已有stream_feed。false时设*written=0，返回NO_REPLY，不改tx_data；此时不刷新保活。
2. 收齐后，若command为ACK或STATUS，静默忽略：written=0、返回NO_REPLY。不要在这里拦截未知命令，否则无法生成INVALID ACK。
3. 复制 `UartCommandContext next_context=*context`，调用is_healthy查询 `service->watchdog`，覆盖副本的communication_ok；原context不改。
4. 定义局部UartFrame reply={0}，只调用一次process_request(app,&request,&next_context,&reply)。false时返回ERROR；这里不调用execute第二次，也不运行step。
5. 用局部uint8_t next_data[40]及size_t next_written接收encode_frame输出。失败返回ERROR，不能提前写调用方发送缓存。
6. 判断请求是否有效：reply为STATUS，或为ACK且载荷结果为OK/REJECTED，才mark_valid(now_ms)。ACK INVALID仍要发应答，但不保活。所有处理失败不保活。
7. 复制next_written字节到tx_data，再设置*written，返回REPLY_READY。不要复制40字节覆盖尾部。

先查旧健康、处理命令，再刷新当前合法帧。因此首次START可能REJECTED但能建立健康；推荐上位机先HEARTBEAT/GET_STATUS，再START。迟到心跳不解除锁存故障，仍需CLEAR_FAULT后START。

## 周期控制由调用方负责

周期到来时读取同一个service.watchdog，得到communication_ok，再调用motion_app_step(app,位置反馈,速度反馈,communication_ok)。本节不增加重复的step包装函数。控制tick发现到期应先处理故障，再处理此后到达的新请求；生产事件顺序需在接入调度前实现并验证，不能只靠本节函数签名保证。

## 一次验证24项

CLion重载CMake后选uart_service_demo。当前占位PENDING/退出2、24项未执行。完成两个函数后应24 PASS、failed=0、退出0。

覆盖初始化、非法参数保持、分段接收/最后字节时间、STATUS黄金字节与尾部保持、目标和启动、只读上下文/连续查询、REJECTED保活、INVALID不保活、坏CRC/噪声后恢复、响应静默过滤、连续两帧、到期故障/显式恢复、旧健康覆盖及发送容量检查。固定字节由Python struct/binascii独立生成，测试不运行实际串口。

旧10入口共368项应保持通过。新24项在核心完成前不计为PASS。半帧超时、错误候选内部回扫、实际UART发送/接收、STM32/FreeRTOS并发及时序仍未实现，本节不代表V1-U01整体验收。

## 2026-11-24：完成验收与逐字节调用的含义

receive_byte每次调用处理一个字节。stream_feed会被调用多次，候选保存在service.parser；未收齐时返回NO_REPLY结束本次调用，后面的处理代码不会执行。下一字节到来时再次调用同一个函数，继续使用原parser。

以8字节START为例，前7次只保存/检查候选；第8次收齐且CRC正确后，才得到UartFrame request并调用一次process_request。encode_frame输入的是新建的reply，生成10字节ACK；它不会把输入再次变成命令或执行应用。GET_STATUS同理输出31字节STATUS。每个有效请求帧执行一次，不代表全局一次或有重传去重；同一序号的新帧仍会再次经过命令处理。

完整24项原检查及新增3项均通过，服务共27项；旧368项通过。本轮尾部由助手按授权补齐，额外保留调用方当前反馈、检查编码失败，既有parser/execute/控制器未修改。

## 后续接收联调项：半帧超时与恢复（非上板前置）

目标：收到半帧后停止一段时间，再收到新消息时丢弃过期候选，让当前字节仍能作为新帧开头。它不同于有效通信500ms超时；半帧间隔暂用50ms作为测试配置，不是板上最终阈值。

一次完成时要覆盖：49ms保留候选、50ms到期、过期后当前AA参与新帧、uint32时钟回绕、恢复后的完整帧正常应答、错误/部分输入不能刷新有效通信时刻。先固定接口和时间语义再实现，保持395项回归；当前没有加入半帧超时代码或新测试，不声称具备任意错误候选内部回扫恢复能力。


## 2026-11-24：下一步改为STM32工程配置

直接按[上板清单](stm32_bringup.md)生成独立固件工程；上述半帧超时在接收适配联调时补齐，不再先安排一轮独立PC练习。软件服务验收结果保持，真实UART/RTOS尚未运行。
