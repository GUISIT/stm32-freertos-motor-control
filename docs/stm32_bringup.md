# STM32实物阶段：CubeMX工程与最小串口/RTOS配置

日期：2026-11-25更新。状态：用户已生成工程，配置核查及Debug/Release链接通过；任务仍为空循环，尚无烧录、真实UART或板上时序数据。下一练习见[真实UART收发](stm32_uart_transport.md)。

## 本轮交付

用户一次完成独立CubeMX工程的新建、时钟、UART/DMA、FreeRTOS任务和代码生成。助手随后检查生成结果、处理CMake引用，继续接入实际UART及板上模型。半帧超时并入接收联调，不再作为上板前的独立主机练习。保留PC仿真与全部已确认首版范围，不采购真实电机/编码器作为前置。

## 工程位置

- 新建MCU工程，精确选择STM32F103C8T6，不从温湿度工程复制整个工程。
- 实际Project Name为PID_Motor_ContolSystem，Project Location为D:/develop/FreeRTOS/PID_Motor_ContolSystem/firmware，保留用户生成名称。
- 已生成目录为firmware/PID_Motor_ContolSystem，.ioc为该目录下PID_Motor_ContolSystem.ioc，无需改名。
- Toolchain/IDE选CMake；固件包沿用已安装STM32Cube FW_F1 V1.8.7。
- 选择按外设生成.c/.h，Keep User Code开启。用新CLion窗口打开firmware/PID_Motor_ContolSystem，不把最外层PC CMake改成ARM。
- 原DHT工程只读参考，其传感器、显示、队列和应用代码不复制。

## 时钟、调试与GPIO

| 项目 | 配置 |
| --- | --- |
| HSE | Crystal/Ceramic Resonator，板载8MHz晶振 |
| PLL | HSE x9，SYSCLK/HCLK=72MHz |
| APB1 | /2，36MHz |
| APB2 | /1，72MHz |
| SYS Debug | Serial Wire，保留PA13/PA14 |
| HAL Timebase | TIM4；自动产生1ms HAL tick，不启用TIM4 PWM通道或GPIO |
| RTOS tick | SysTick，1000Hz |
| 心跳LED | PA7 GPIO_Output、Push-Pull、Low初值、Low speed，标签LED_GREEN |

TIM4内部计时不占用PB6..PB9通道引脚。TIM2留给以后PA0/PA1电机PWM，不沿用旧DHT的TIM2 HAL时基。本轮不启用PWM、编码器、CAN、ADC、I2C和OLED；DRV8833与马达暂不接入控制输出，控制对象仍是软件模型。

## USART2与DMA

学习板原理图确认板载CH343P连接USART2，PA2为MCU TX、PA3为MCU RX；PC通过板上USB口通信，无需额外USB转串口模块。CH343P驱动/COM枚举和物理连通仍待接板验证。

| 项目 | 配置 |
| --- | --- |
| USART2 | Asynchronous，PA2 TX / PA3 RX |
| 格式 | 115200、8 data bits、None parity、1 stop bit |
| 模式 | TX and RX，无硬件流控，oversampling 16 |
| RX DMA | DMA1 Channel6，Peripheral to Memory，Circular，Priority High |
| TX DMA | DMA1 Channel7，Memory to Peripheral，Normal，Priority Low |
| 两路公共设置 | Peripheral increment关、Memory increment开、两端对齐Byte |
| 接收API（后续） | HAL_UARTEx_ReceiveToIdle_DMA，本机HAL包已确认提供 |
| 发送API（后续） | HAL_UART_Transmit_DMA，本机HAL包已确认提供 |

DMA Priority是通道仲裁，不是NVIC抢占优先级。暂不写DMA回调业务。旧DHT的RX为Normal模式，本项目为Circular，不能直接复制其IDLE后重启DMA的处理。后续回调按当前位置计算新增数据，处理HT/TC/IDLE与绕回，不把回调当成协议帧边界。

## NVIC

Priority Group选4个抢占位、0个子优先级位（NVIC_PRIORITYGROUP_4）。配置后检查生成文件，不凭界面名称猜数值。

| 中断 | 抢占优先级 | 子优先级 |
| --- | ---: | ---: |
| USART2_IRQn | 5 | 0 |
| DMA1_Channel6_IRQn | 5 | 0 |
| DMA1_Channel7_IRQn | 5 | 0 |
| TIM4_IRQn（HAL tick） | 15 | 0 |
| SysTick / PendSV | 15（内核配置） | 0 |

FreeRTOSConfig中configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY应为5，最低优先级15。数字越小，硬件优先级越高；使用FromISR API的中断不能设成0..4。只使用允许在中断调用的API并遵守其限制，控制/协议业务留在任务里。依据：https://www.freertos.org/Documentation/02-Kernel/03-Supported-devices/04-Demos/ARM-Cortex/RTOS-Cortex-M3-M4

## FreeRTOS

选择CMSIS_V2，heap_4、动态分配、configTICK_RATE_HZ=1000、configTOTAL_HEAP_SIZE=8192。暂保留其他默认配置，不启用还没有提供处理函数的自定义hooks。

删除defaultTask，创建两个业务任务：

| Task | Entry | Priority | 实际栈字节 | CubeMX若标注Words则填写 |
| --- | --- | --- | ---: | ---: |
| ControlTask | StartControlTask | osPriorityAboveNormal | 2048 | 512 |
| UartTxTask | StartUartTxTask | osPriorityNormal | 1024 | 256 |

若界面标注Bytes则填写2048/1024。生成后的osThreadAttr_t.stack_size使用字节，预期分别为512*4与256*4，不能误填成512/256字节。本轮不创建自定义队列/信号量，发送条目类型和容量在接入代码时统一定义。内核仍可能创建Idle和Timer任务，“两个”仅指业务任务。

职责固定如下，避免两个任务同时改同一个app：

```text
UART RX DMA -> 接收缓冲/事件
                     |
                     v
ControlTask：唯一持有MotionApp、UartService、模型
             有界处理接收字节/协议；按10ms目标周期控制与模型推进
                     |
                     v
              完整应答副本队列（后续创建）
                     |
                     v
UartTxTask：发送与等待DMA完成，缓冲区保持到传输结束
```

ControlTask不阻塞发送；TX队列满、接收溢出与每拍字节处理上限必须在适配实现时明确并测量。DMA/UART中断不执行PID。周期执行使用固定释放时刻，不简单把osDelay(10)视为精确10ms周期。时间参数来自统一RTOS tick；1000Hz时1tick=1ms，最终抖动和耗时实测。

## 一次完成后的检查点

生成后应看到：PID_Motor_ContolSystem.ioc、Core/Src/main.c、usart.c、dma.c、freertos.c、stm32f1xx_hal_timebase_tim.c、Drivers、Middlewares、startup汇编、链接脚本、CMakeLists和cmake/gcc-arm-none-eabi.cmake。

1. .ioc芯片确为C8T6；链接脚本Flash=64K、RAM=20K，不依赖超标容量。
2. 主时钟72MHz、UART2 PA2/PA3，HAL TIM4、RTOS SysTick分离。
3. RX Circular/Channel6，TX Normal/Channel7，三个UART/DMA IRQ为5。
4. 两任务存在，实际栈大小正确；main中MX_DMA_Init在MX_USART2_UART_Init之前。暂保留生成的任务循环，先不塞入旧main或多个app副本。
5. 生成结束即完成本轮练习。助手接下来检查并构建ELF、链接七个已有模块、布置接收/发送适配与板上模型实现。

不要把tests/*_demo.c加入固件，不替换生成的main，不把PC动态库目标直接用于裸机。串口进入二进制协议后不混发printf文本，后续日志另设通道或明确封装。

## 后续板上验收目标

PC发GET_STATUS，板上返回真实STATUS；命令驱动板上软件模型完成定位/停止/超时/显式恢复；至少60s通信与控制并行运行，记录周期、执行耗时、超周期次数、栈余量和Flash/RAM占用。以上尚未执行，具体测量判据在代码集成前固定。

参考：ST RM0008（UART/DMA映射）https://www.st.com/resource/en/reference_manual/cd00171190.pdf ；STM32F103C8资源 https://www.st.com/content/st_com/en/products/microcontrollers-microprocessors/stm32-32-bit-arm-cortex-mcus/stm32-mainstream-mcus/stm32f1-series/stm32f103/stm32f103c8.html 。

## 2026-11-25检查结论

上述配置已核查，七模块和收发练习骨架接入固件CMake，Debug/Release均链接。当前RAM13,472B，Debug Flash21,588B/Release Flash12,584B；运行时资源未测。堆为8192B，不需因FootprintOK元数据继续扩大。下一轮填写uart_transport.c和freertos.c用户区域，完成PC查询往返；详见stm32_uart_transport.md。
