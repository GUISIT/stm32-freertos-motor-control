# 真实USART2与FreeRTOS：一次完成查询收发链

## 当前教学配置与实板进度（2026-11-30）

当前watchdog为5000ms，网页查询1000ms。下文500ms/100ms是此前配置，非当前教学参数。已观察软件模型设位置、运行、超时锁存、显式清除/再启动和停止；见test_report.md最新记录。网页自动发送会禁用其他单次发送；暂停后操作并在5秒内恢复，讲解时先停机再关闭自动发送。当前自动发送已关闭。未完成控制时序、栈/堆和全面异常验收。

日期：2026-11-30更新。状态：收发适配、TX帧队列、UartTxTask及ControlTask均已完成初版软件审查，查询收发链已在代码中连接并通过ARM Debug构建（RAM 13752 B、Flash 38092 B）。当前按用户要求逐函数完成，本文保留完整链路参考；用户已提供首次实板GET_STATUS往返截图，8字节请求与31字节STATUS字段/CRC一致；用户已反馈分包、连帧、坏CRC后恢复通过；持续查询、启动拒绝及时序资源验收待测。板上motor_model已接入ControlTask并通过ARM编译（最新RAM 13752 B、Flash 39332 B），已补命令处理后的保活重查。闭环位置运动、启停、超时和恢复的实板验收待完成。

## 目标与文件

常规练习以代码审查为主，不再每轮新建模拟检查脚本；运行验证集中到本阶段实板链路联调。

本轮只做一条完整链：PC发GET_STATUS → USART2循环DMA → RX流缓冲 → ControlTask逐字节交给既有服务 → 完整应答副本队列 → UartTxTask发送DMA → PC收到STATUS。下一轮再接板上电机模型及控制周期测量。本轮不接DRV8833，不把零当成真实反馈。

用CLion独立打开 `D:/develop/FreeRTOS/PID_Motor_ContolSystem/firmware/PID_Motor_ContolSystem`。CMake已引用七个src模块及新uart_transport.c，不需要再写构建配置。只填写Core/Src/uart_transport.c，并修改Core/Src/freertos.c的USER CODE区域；接口在Core/Inc/uart_transport.h。保持顶层PC工程及七个核心模块不变。

```text
PC发送字节
   ↓ USART2 DMA写入永久的256字节数组
RX事件回调：只取新增片段 → 512字节RX StreamBuffer
   ↓ 非阻塞读取，一个字节一个字节处理
ControlTask：唯一持有MotionApp/UartService，产生完整应答
   ↓ Queue复制一整个UartTxFrame，深度4
UartTxTask：取出副本 → TX DMA → 等完成信号 → 才允许复用副本
   ↓
PC收到字节
```

这里有三个不同问题，才需要三个RTOS对象：流缓冲保存没有业务边界的接收字节；队列保存有长度的完整应答副本；二值信号量让发送任务等待一次DMA完成。没有任何对象用来让两个任务共同修改app，因此不需要app互斥锁。

## 一、先理解三个接口和持久数据

| 接口 | 谁调用 / 输入 | 输出与作用 | 与后续关联 |
| --- | --- | --- | --- |
| uart_transport_start(void) | ControlTask启动时一次 | bool；创建接收流、发送完成信号量，启动循环接收 | 成功后才能read；此时两个回调才有有效对象 |
| uart_transport_read(data, capacity) | ControlTask；调用方可写数组及容量 | 实际取出的字节数，零表示当前无可交付数据；不等待 | 取到的每个byte交给uart_service_receive_byte |
| uart_transport_send(data, length) | UartTxTask；完整应答副本及长度 | bool；启动发送并等到完成或安全中止后返回 | 返回后该任务才能复用自己的frame |

在uart_transport.c文件作用域定义static：256字节DMA数组、StreamBufferHandle_t、SemaphoreHandle_t、uint16_t上次DMA位置、volatile bool接收溢出锁存、volatile uint32_t溢出计数。数组不能放在start局部栈上，因为start返回后DMA仍会写它。ISR写/任务读的状态需可见；volatile不替代队列、流缓冲的同步，也不保证任意复合操作原子。

在freertos.c的USER CODE PTD中定义UartTxFrame：uint16_t length，以及uint8_t data[UART_PROTOCOL_MAX_FRAME]。Variables中定义static QueueHandle_t tx_queue和发送失败计数。队列项是结构体本身，不能只排入临时数组指针。

## 二、初始化与接收

start的处理顺序：拒绝重复启动 → xStreamBufferCreate(512, 1) → xSemaphoreCreateBinary() → 检查两个对象 → 上次位置和溢出状态清零 → HAL_UARTEx_ReceiveToIdle_DMA(&huart2, dma_array, 256)。检查每个返回值；失败撤销此次创建的对象、句柄归空，不开始解析。成功后不在每次IDLE重启DMA，也不禁用HT事件。

HAL_UARTEx_RxEventCallback的huart表示哪路UART，Size表示DMA数组内写到哪里，**不是这次新增字节数，也不是协议帧长度**。保留已有参数检查，先确认流缓冲已创建且没有溢出，再按上次位置previous判断：

| previous | Size | 本次交付区间 | 新增量 |
| ---: | ---: | --- | ---: |
| 0 | 8 | [0,8) | 8 |
| 8 | 19 | [8,19) | 11 |
| 19 | 19 | 无，重复事件 | 0 |
| 240 | 256 | [240,256) | 16 |
| 256 | 6 | [256,256)为空，再[0,6) | 6 |
| 240 | 6 | [240,256)，再[0,6) | 22 |

一般规则：Size>previous复制一段；Size<previous先复制尾段再复制头段；相等不复制。每次用xStreamBufferSendFromISR，检查返回量是否等于本段长度。一次回调使用同一个BaseType_t woken=pdFALSE，结束时portYIELD_FROM_ISR(woken)。最后更新previous=Size；Size=256时保留256，避免把重复的256事件当成新一整圈。

复制不足说明软件接收缓冲已溢出：锁存错误、增加计数，后续不再交付字节，不能把已经丢字节的残段继续执行为命令。首轮通过复位恢复，不尝试在ISR里重建服务。本策略不声称任意流量下无丢包；UART过载/错误恢复和模型故障联动在后续板上联调完成。

HT、TC与IDLE可能都进入回调；USART2和DMA6已设相同抢占优先级5，不能互相抢占，保持单一串行写入路径。中断延迟不能长到DMA覆盖未处理数据；115200/8N1下半个256字节数组约11.1ms，实际服务延迟仍需测。先不在回调里printf、解析协议或执行PI。

read检查指针、容量、句柄和溢出锁存后，用xStreamBufferReceive(rx_stream, data, capacity, 0)非阻塞取数据，返回其真实返回值；空缓存不阻塞ControlTask。

## 三、发送与缓冲区生命周期

send除已有长度检查外，要检查完成信号量存在。处理顺序：以零等待取走旧完成信号 → HAL_UART_Transmit_DMA(&huart2, ..., (uint16_t)length) → 若启动失败返回false → xSemaphoreTake(done, pdMS_TO_TICKS(100))等待完成。

HAL_UART_TxCpltCallback只处理USART2且句柄有效的情况，用xSemaphoreGiveFromISR及portYIELD_FROM_ISR唤醒发送任务。完成回调可能先于xSemaphoreTake到达，二值信号仍能记住这次完成。

等待超时要调用HAL_UART_AbortTransmit，只停止TX，保持RX；检查中止结果并确认DMA不再读取这块内存，才能返回false并复用frame。如果无法确认停止，进入错误处理，不归还仍被DMA使用的缓冲。发送失败不重新执行上一条运动命令，也不自动补发START。这里不调用会一起停止RX的HAL_UART_DMAStop。

## 四、两个任务一次接齐

freertos.c的USER CODE Includes加入uart_transport.h、uart_service.h、queue.h、math.h。task.h和FreeRTOS.h已由生成文件包含。

1. RTOS_QUEUES区域：xQueueCreate(4, sizeof(UartTxFrame))，检查非NULL。RTOS_THREADS区域检查两个osThreadNew句柄，失败进入Error_Handler。所有对象初始化成功才能运行链路。
2. StartControlTask循环外：持久的MotionApp、UartService，初始化既有配置（位置Kp=.5，速度Kp=2，Ki=8，限速=.8，限压=6，dt=.01）与500ms看门狗，检查返回值；调用一次uart_transport_start。初始化失败不继续解析。对象必须跨循环保存，不能每拍重新init。
3. 本轮还没有模型，UartCommandContext的position/speed均填NAN，communication_ok初值false（服务会按看门狗查询覆盖），max_abs_position_mrad取10000。状态查询读取app初始快照，返回feedback_valid=false；START会被拒绝。此处NAN表示尚无反馈，不能拿它调用模型积分。
4. 保存TickType_t last_wake=xTaskGetTickCount()。循环每次最多处理128字节，最后vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10))。这是10ms目标释放间隔；实际抖动尚待测。不要使用工作结束后再osDelay(10)来假定固定周期。
5. 每处理一个字节前先看uxQueueSpacesAvailable(tx_queue)>0；满则结束本拍接收处理。然后用uart_transport_read(&byte, 1)取一个字节，返回0则结束。不先一次读128字节，因为队列满时，已从流缓冲取出但没处理的剩余字节容易丢失。只有ControlTask生产应答，预留一个空位足够接纳当前byte至多产生的一帧；TxTask只会腾出更多空位。
6. 为当前byte准备独立40字节发送缓存和size_t written=0，调用现成服务：

```c
UartServiceResult result = uart_service_receive_byte(&service, &app, byte, (uint32_t)xTaskGetTickCount(), &context, tx_data, sizeof tx_data, &written);
```

当前configTICK_RATE_HZ=1000，因此这里tick数就是毫秒；若将来改tick率必须显式换算。context是当前反馈快照，tx_data是服务输出的**应答**，并不是把请求重新组装一次。

7. 按枚举处理result：NO_REPLY继续收；REPLY_READY将written检查为1..MAX_FRAME、转换成uint16_t，复制tx_data的written字节到UartTxFrame.data，然后xQueueSend(tx_queue, &frame, 0)；ERROR记录并停止本拍处理。不能写if(result)，因为ERROR=-1也会被当成真。队列发送意外失败应记录并进入可诊断错误路径，不能静默丢失已执行命令的应答。
8. 可每50次循环翻转PA7绿色LED，作为任务活着的观察点；不要拿肉眼闪烁宣称精确周期。本轮不调用motion_app_step，不伪造板上闭环结果。
9. StartUartTxTask：循环里xQueueReceive(tx_queue, &frame, portMAX_DELAY)，取到后uart_transport_send(frame.data, frame.length)，失败增加计数。frame在整个send等待期间保持有效；发送任务不访问app/service。

收到串口字节不等于一条命令，生成应答也不等于DMA已经发完。用这条链把三个时刻分开：服务在最后字节执行一次请求；Queue复制应答；TxTask随后发送。控制任务不等待串口完成。

## 五、编译和实板验证

当前按函数逐项实现与检查；整条收发链完成后再进行本节实板验收。构建目标仍是PID_Motor_ContolSystem.elf，先选Debug。通过ST-Link烧录/调试，确认能分别到两个任务入口；HAL uwTick与FreeRTOS xTickCount持续递增。板上USB连PC后查看实际COM号，串口工具115200/8N1，HEX发送/接收，关闭自动CRLF。暂不在协议UART混发文本日志。

GET_STATUS黄金请求（seq=0x2A）：`AA 55 01 00 2A 06 9F 7B`。CRC由Python标准库binascii.crc_hqx独立核对，不依赖待验证的硬件收发代码。

| 案例 | 输入操作 | 应观察到 |
| --- | --- | --- |
| 正常查询 | 发上述8字节 | 恰好一帧31字节STATUS，seq=2A，state=STOPPED、fault=NONE、反馈无效，初始五数为零 |
| 分两次发送 | 先发AA550100，再发2A069F7B | 第一段无应答，第二段后恰好一帧 |
| 两帧连续 | 将请求重复拼接为16字节发送 | 两个STATUS，不因一次回调含两帧而漏掉 |
| CRC错误后恢复 | 修改最后CRC一个字节，随后发正确完整请求 | 坏帧不应答，下一正确帧恢复 |
| 暂无反馈时启动 | 发送合法START帧 | ACK/REJECTED，不能进入RUNNING |
| 重复查询 | 每100ms查一次，观察至少10s | 每次seq匹配，LED持续，收发计数可解释，无RX溢出 |

保留串口原始HEX和实际测试时长。无法列出实测结果的项目仍标待测；不把构建成功算作上述通过。半帧超时与UART硬件错误恢复在本次收发联调后补入同一硬件阶段，不新增独立PC练习。

## 后续已经排好的阶段

查询链上板通过后：在ControlTask接入轻量电机模型 → 每拍先检查此前通信是否已过期并执行保护，再处理新请求，避免晚到心跳掩盖超时 → 控制/模型推进 → PC脚本发位置目标和保活、收状态 → 测量周期/执行耗时/栈/运行堆。控制模型和UART并行后再完成CAN软件编解码。当前不宣称这些功能已经实现。

API依据以工程内FW_F1 V1.8.7源码为准；可对照[ST F1 HAL UART源码](https://github.com/STMicroelectronics/stm32f1xx-hal-driver/blob/master/Src/stm32f1xx_hal_uart.c)及[FreeRTOS流缓冲的单写者/单读者约束](https://docs.aws.amazon.com/freertos/latest/userguide/inter-task-coordination.html)。
