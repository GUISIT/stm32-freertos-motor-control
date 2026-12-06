# STM32固件工作区

实际工程：`D:/develop/FreeRTOS/PID_Motor_ContolSystem/firmware/PID_Motor_ContolSystem`，.ioc同名。沿用用户生成名称，以独立CLion窗口打开此子目录。最外层项目仍是PC仿真及主机测试，不改成ARM工程。

2026-11-25已核查配置、完成Debug和Release链接。固件CMake直接引用../../src中的七个核心模块及Core/Src/uart_transport.c。后者只是本轮练习TODO，freertos.c两个任务仍为空循环；尚无实际串口或板上控制结果。

- [配置与资源清单](../docs/stm32_bringup.md)
- [下一练习：真实UART DMA收发](../docs/stm32_uart_transport.md)
- [构建证据](../docs/evidence/stm32_generated_review_20261125.json)

本机CMake/Ninja/ARM GCC已具备，终端需在PATH可找到arm-none-eabi-gcc及ninja，再在工程目录运行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

产物为build/Debug/PID_Motor_ContolSystem.elf。不要复制旧DHT工程或测试demo的main。仅在USER CODE区域接入任务业务；新增适配文件与CMake用户源列表保留。
