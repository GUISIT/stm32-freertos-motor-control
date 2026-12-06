# STM32 FreeRTOS Real-Time Motor Control System

**基于 STM32F103C8T6 与 FreeRTOS 的实时单轴运动控制系统（V1.0）**

一个从零手写、面向工程实践与可验证性的嵌入式运动控制项目：将与硬件解耦的 C11 位置/速度双环控制、安全状态机、UART/CAN 双通信协议部署到真实 STM32F103C8T6（FreeRTOS + DMA）上，并配套 PC 一键全量回归、STM32 命令行自动化验收、DWT 微秒级时序与任务栈/堆实测，以及 MATLAB/Simulink + Stateflow 联合仿真对标。

> **诚实边界说明**：V1.0 聚焦于**嵌入式软件架构、控制算法、FreeRTOS 实时调度、DMA 通信、协议解耦与自动化验证**。STM32 板上反馈由轻量级软件直流电机模型产生，CAN 目前完成与硬件解耦的软件协议层与 UART 同语义对照；真实有刷/编码器电机、DRV8833 功率驱动电气闭环与物理 CAN 收发器规划为 V2.0 硬件扩展。

---

## 核心特性与实测指标（V1.0）

| 维度 | 实现内容 | 实测验证结果 |
|---|---|---|
| **双环控制算法** | 位置 P 外环 + 速度抗积分饱和 PI 内环（候选状态条件积分）+ 速度/电压双限幅 | PC 模型 `±1 V` 持续饱和后目标归零，恢复时间由普通 PI 的 **`15.31 s`** 降至 **`1.69 s`** |
| **安全状态机** | `STOPPED / RUNNING / FAULT` 三态机；通信超时/非法反馈/溢出即时清输出与积分，故障锁存，显式清除回 `STOPPED` | `motion_app_demo` **108/108 PASS** + PC 动态故障场景 + 实板闭环验证 |
| **FreeRTOS + DMA 架构** | `ControlTask`（10 ms `vTaskDelayUntil`）独占状态机与模型、`UartTxTask` 独占 TX DMA（零互斥锁） | `USART2` 循环 RX DMA → `StreamBuffer` → 协议解析 → 按值拷贝 `Queue` → Normal TX DMA + 二值信号量 |
| **实板时序与内存** | Cortex-M3 DWT 周期计数（72 MHz）+ FreeRTOS `uxTaskGetStackHighWaterMark` / `heap_4`（65 s 运行 + 100 ms 串口并发） | 6000 轮 `overrun = 0`，均值周期 `9999.96 us`，执行耗时均值 `369.28 us`（3.69%）/ 峰值 `784.39 us`（7.84%）；堆 `4208/8192 B`（51.37%），`ControlTask` 栈峰值 `732/2048 B`，`UartTxTask` 栈峰值 `240/1024 B`，`tx_failure_count = 0` |
| **UART + CAN 双协议解耦** | 共享 6 条控制语义；UART（`AA 55` + CRC16-CCITT + 23 B 状态帧）实板验证；CAN 2.0A 方案 B（11 位优先级 ID、`STOP` 最高优先、1 B 位掩码 + `STATUS_1/STATUS_2` 双 8 B 定点帧）离线验证 | 实板 UART `smoke` **4/4** + `closed-loop` **11/11**；离线 `can_protocol_demo` **21/21** + `can_command_demo` **13/13**（含 UART/CAN 双实例同语义对照），ARM GCC 交叉检查 **0 警告** |
| **Simulink / Stateflow** | 参数与模型分离（`motor_params.m`），连续电机子系统（1 ms `ode4`）+ 10 ms 离散双环 MIL + Stateflow 三态安全状态机 | **MIL vs 手写 C SIL vs STM32 实板**三方对标；定位并修正前向/后向欧拉 1 拍积分相位差，MIL-SIL 最大位置差由 `1.737 mrad` 降至 **`0.022 mrad`**（缩小 79 倍） |
| **一键全量回归** | `tools/run_pc_regression.py` + `tools/stm32_board_tool.py`（零依赖 Win32 串口 + OpenOCD/ARM GDB） | PC 全量回归 **32/32 ALL PASS**（`20.80 s`，20 个 C 目标 + 9 套 Python 检查 + ARM 构建/交叉语法，**0 警告**） |

---

## 系统架构

```text
PC 自动化脚本 / 上位机
   │  UART 115200 8N1 (AA 55 + Len + Seq + Cmd + Payload + CRC16-CCITT)
   ▼
USART2 Circular RX DMA (256 B) ──(ReceiveToIdle ISR)──▶ RX StreamBuffer (512 B)
                                                                │ 非阻塞逐字节读取
                                                                ▼
                                           ControlTask (10 ms vTaskDelayUntil, 高优先级)
                                           ├─ CommWatchdog 通信超时前置检查
                                           ├─ UartService 帧解析与命令分发 (同语义亦支持 src/can_*)
                                           ├─ MotionApp 三态机 (STOPPED / RUNNING / FAULT)
                                           ├─ Position P + Anti-Windup Speed PI + 双限幅
                                           ├─ 轻量直流电机模型 (10×1 ms Euler 子步)
                                           └─ DWT 计时 (control_timing) + 窗口外栈/堆采样 (system_resources)
                                                                │ 按值拷贝 UartTxFrame (Queue 深度 4)
                                                                ▼
                                           UartTxTask (阻塞取帧 → Normal TX DMA → 二值信号量等待 / 超时 AbortTransmit)
                                                                │
                                                                ▼
                                                      PC 接收 ACK / STATUS
```

---

## 实测成果展示

### 1. Simulink MIL vs 手写 C SIL vs STM32 实板三方对标（`+1 rad` 阶跃，MIL-SIL 最大位置差 `0.022 mrad`）
![Simulink MIL vs 手写 C SIL vs STM32 实板三方对标](simulink/mil_sil_board_comparison.png)

### 2. STM32 真板闭环与通信超时故障恢复自动化验收（`+1 rad` / `-1 rad` / `STOP` / `5.5 s` 超时锁存 / 显式清故障恢复）
![STM32 实板闭环与故障恢复验收](docs/assets/board_closed_loop_response.png)

### 3. STM32 65 s 运行态 + 100 ms 串口保活并发负载测试（6000 轮 DWT `overrun = 0`，`tx_failure_count = 0`）
![STM32 65s 运行态并发负载测试](docs/assets/board_timing_load_response.png)

### 4. Simulink + Stateflow 18 s 安全状态机联调（`2 s` 断联锁存 `FAULT`、断联清故障与故障直启被拒、`6 s` 显式清除、`8 s` 电平复位无积分冲击重启）
![Simulink Stateflow 18s 安全状态机联合仿真](docs/evidence/simulink_stateflow_scope_20261206.png)

---

## 目录结构

```text
.
├── src/                        # 与硬件/HAL 解耦的纯 C11 核心模块
│   ├── speed_controller.c/.h   # 速度 P / I / PI / 条件积分抗饱和 / 速度与电压限幅
│   ├── position_controller.c/.h# 位置 P 与双环组合控制器（含完整入口与本拍结果校验）
│   ├── motion_app.c/.h         # 三态安全状态机、故障锁存、显式恢复与只读状态快照
│   ├── motor_model.c/.h        # STM32 板上轻量直流电机模型（10×1 ms 显式 Euler）
│   ├── uart_protocol.c/.h      # AA 55 帧编解码、CRC16-CCITT、逐字节流式分帧器
│   ├── uart_command.c/.h       # 六命令分发、ACK 与 23 B STATUS 报文构造
│   ├── comm_watchdog.c/.h      # 无符号回绕安全通信看门狗
│   ├── uart_service.c/.h       # 字节流 + 看门狗 + 应答路由完整服务
│   ├── can_protocol.c/.h       # CAN 2.0A 方案 B：优先级 ID、1 B 位掩码、双 8 B 定点状态帧
│   └── can_command.c/.h        # CAN 命令分发、广播静默过滤与 ACK/STATUS 路由
├── tests/                      # 20 个 PC 端 C11 单元测试与 UART/CAN 同语义对照入口
├── firmware/
│   └── PID_Motor_ContolSystem/ # STM32CubeMX + FreeRTOS + CMake 固件工程 (STM32F103C8T6)
├── sim/                        # Python 教学电机模型 (RK4)、闭环仿真与 8 套自动检查
├── simulink/                   # MATLAB R2026b / Simulink MIL、三方对标脚本与 Stateflow 模型
├── tools/
│   ├── run_pc_regression.py    # V1-D01 一键全量回归（32 项：PC C + Python + ARM 检查）
│   ├── stm32_board_tool.py     # STM32 CLI 工具（ports/build/flash/inspect/status/accept）
│   └── check_stm32_board_tool.py
├── docs/                       # 架构、设计决策、开发日志、测试报告、硬件边界、面试复盘与证据
└── CMakeLists.txt              # PC 主机 C11 构建与全部 20 个测试目标 + 共享库
```

---

## 快速复现

### 1. PC 一键全量回归（无需开发板，约 20 s）

```powershell
# 首次运行如未建虚拟环境：
# python -m venv --system-site-packages .venv
# .\.venv\Scripts\python.exe -m pip install -r requirements.txt

.\.venv\Scripts\python.exe tools\run_pc_regression.py
```

输出机器可读摘要至 `output/pc_regression/<timestamp>/summary.json`，覆盖 PC C11 构建（0 警告）、20 个 C 测试目标、9 套 Python 检查及 ARM 固件/CAN 交叉语法检查。

### 2. STM32 实板一键烧录、验收与 DWT / 栈堆读取

> 运行前请先关闭占用 ST-Link 的调试器会话与占用串口的串口助手。

```powershell
.\.venv\Scripts\python.exe tools\stm32_board_tool.py ports
.\.venv\Scripts\python.exe tools\stm32_board_tool.py flash
.\.venv\Scripts\python.exe tools\stm32_board_tool.py accept --port COM3 --mode smoke
.\.venv\Scripts\python.exe tools\stm32_board_tool.py accept --port COM3 --mode closed-loop
.\.venv\Scripts\python.exe tools\stm32_board_tool.py accept --port COM3 --mode timing-load --duration-s 65 --inspect-after
```

### 3. MATLAB / Simulink + Stateflow 仿真（MATLAB R2026b）

在 MATLAB 中将当前目录切到 `simulink/`，命令行执行：

```matlab
compare_mil_sil_board   % 运行 Simulink MIL，并与手写 C SIL、STM32 实板日志三方对标
stateflow_scenario      % 加载 18 s 剧本，打开并运行 dc_motor_stateflow.slx
```

---

## 工程文档索引

- [首版范围与验收矩阵](docs/project_scope.md) · [系统架构](docs/architecture.md) · [硬件规划与边界](docs/hardware.md)
- [设计决策](docs/design_decisions.md) · [开发日志](docs/development_log.md) · [测试报告](docs/test_report.md) · [面试复盘笔记](docs/interview_notes.md)
- [CAN 方案 B 协议说明](docs/can_protocol.md) · [STM32 UART/FreeRTOS 集成说明](docs/stm32_uart_transport.md) · [完整学习历程归档（旧 README）](docs/study_log_archive.md)
