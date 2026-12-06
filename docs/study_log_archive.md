# 实时电机运动控制学习项目

## 2026-12-06：V1.0 正式封板 — 一键全量回归（V1-D01）32/32 ALL PASS

新增一键回归入口 [run_pc_regression.py](tools/run_pc_regression.py)，并补齐 [.gitignore](.gitignore) 过滤固件/Simulink 构建与缓存目录。实跑结果：**32/32 项全部通过（总耗时 `20.80 s`，退出码 0）**，覆盖：
- PC C11 构建（0 警告）+ 全部 **20 个 C 单元测试目标**（控制算法、三态机、UART 完整协议与服务、CAN 方案 B 编解码及 UART/CAN 同语义对照）；
- 全部 **9 套 Python 检查**（教学电机模型、P/PI/抗饱和/位置双环六工况、应用启停/通信故障/非法反馈动态场景、STM32 板级工具 13 项离线测试）；
- ARM Cortex-M3 Debug 固件构建 + CAN 模块交叉语法检查（0 警告）。
- 机器可读汇总：[summary.json](output/pc_regression/20261206_133256/summary.json)。

### 一键复现速查（PC 回归 + 实板验收 + Simulink 三方对标）

```powershell
# 1. PC 一键全量回归（C + Python + ARM 检查，约 20 s）
.\.venv\Scripts\python.exe tools\run_pc_regression.py

# 2. STM32 实板自动化验收（需先停止 CLion 调试与串口助手占用）
.\.venv\Scripts\python.exe tools\stm32_board_tool.py flash
.\.venv\Scripts\python.exe tools\stm32_board_tool.py accept --port COM3 --mode closed-loop
.\.venv\Scripts\python.exe tools\stm32_board_tool.py accept --port COM3 --mode timing-load --duration-s 65 --inspect-after

# 3. MATLAB R2026b 命令行（切到 simulink/ 目录）
# compare_mil_sil_board   % Simulink MIL vs 手写 C SIL vs STM32 实板三方对标 (0.022 mrad)
# stateflow_scenario      % 加载 18 s 剧本后运行 dc_motor_stateflow.slx
```

至此 [首版范围与验收](docs/project_scope.md) 全部验收项（`V1-C01/C02`、`V1-M01/M02`、`V1-A01`、`V1-U01`、`V1-N01`、`V1-B01`、`V1-R01/R02`、`V1-D01`）外加 Simulink MIL/Stateflow 拓展均已完成并留存证据；真实电机/编码器、DRV8833 功率驱动与物理 CAN 收发器保留为 V2.0 硬件阶段。

## 2026-12-06：Simulink + Stateflow 三态安全状态机联合仿真通过

用户在 [dc_motor_stateflow.slx](simulink/dc_motor_stateflow.slx) 中独立完成 10 ms 离散 **Stateflow Chart**（`STOPPED / RUNNING / FAULT` 三态、`entry:` 动作与 4 条安全转移条件），并与 `DC MOTOR PLANT` 及双环控制器联调（`Product` 输出失能切零 + `Discrete-Time Integrator` 电平外部复位 `reset_int`）；由 [stateflow_scenario.m](simulink/stateflow_scenario.m) 驱动 18 s 全场景剧本并一次性跑通：

- `0.5 s` 启动进入 `RUNNING`；`2.0 s` 断联立即跳 `FAULT`、实际电压垂直归零、电机惯性滑行静止；
- `3.0 s` 断联中清故障被拒、`4.0 s` 通信恢复仍锁存 `FAULT`、`5.0 s` 故障态直接 `START` 被拒；
- `6.0 s` 显式清故障回到 `STOPPED`（仍 `0 V`）；`8.0 s` 重新 `START` 无积分突变平滑收敛至 `+1.000 rad`；`15.0 s` 正常 `STOP` 归零。
- 证据截图：[simulink_stateflow_scope_20261206.png](docs/evidence/simulink_stateflow_scope_20261206.png)（MATLAB R2026b Stateflow JIT 离线仿真，不涉及自动代码生成或真实电机）。

## 2026-12-05：Simulink MIL 建模与 MIL / 手写 C SIL / STM32 实板三方对标

在 `simulink/` 目录新增 MATLAB R2026b / Simulink 仿真模块，参数由 [motor_params.m](simulink/motor_params.m) 统一管理，与 PC/STM32 模型保持一致：

- **开环电机（`dc_motor_open_loop.slx`）**：固定步长 `ode4`（RK4，1 ms），`6 V` 阶跃稳态速度约 `1.463 rad/s`、电流约 `2.927 A`、`5 s` 位置约 `6.086 rad`，与既有 Python 开环模型一致。
- **10 ms 离散双环 MIL（`dc_motor_closed_loop_mil.slx`）**：将 11 个电机模块封装为 `DC MOTOR PLANT` 子系统，外接 `Zero-Order Hold`（10 ms 采样）、位置 P + 速度离散 PI 与速度/电压双限幅，完成 `+1 rad` 无超调阶跃收敛。
- **三方定量对标（[compare_mil_sil_board.m](simulink/compare_mil_sil_board.m) → [mil_sil_board_comparison.png](simulink/mil_sil_board_comparison.png)）**：
  - 将 Simulink MIL 与手写 C SIL（[positive_step.csv](output/position/verified_20261119/positive_step.csv)）逐拍作差：离散积分器选 **Forward Euler** 时最大位置差 **`1.737 mrad`**（因比手写 C 先更新后输出慢 1 拍相位）；改为 **Backward Euler** 对齐手写 C 离散方程后，最大位置差骤降至 **`0.022 mrad`**（缩小约 **79 倍**，达单精度浮点/边界精度量级）。
  - 同图叠加 STM32 实板串口实测数据（[status.csv](output/board_acceptance/20261203_201135_closed-loop/status.csv)），三条曲线高度吻合。
- **边界**：本次 SIL 对标复用已编译运行的手写 C 闭环数据（MATLAB 尚未安装本地 MEX C 编译器以运行 `C Caller` 块），Stateflow 与 Embedded Coder 自动代码生成留作后续可选扩展。

## 2026-12-04：CAN 命令分发与 UART/CAN 同语义对照验收通过（V1-N01 收尾）

用户完成 [can_command.c](src/can_command.c) 核心函数 `can_command_process_frame()`，打通 CAN 接收解码 → `MotionApp` 状态机执行 → 1 帧 `ACK` / 2 帧 `STATUS` 应答路由；助手按授权将其余两处 `REJECTED` 分支与 `START` 统一整理为三目表达式并清理 `TODO`。

- **全量主机 C 回归**：PC 端全部 **20 个 C 可执行测试目标**（含 `can_protocol_demo` 21/21、`can_command_demo` 13/13）以 C11 `-Wall -Wextra -Wpedantic` 构建 **0 警告**、**20/20 全部通过**（退出码 0）。
- **UART/CAN 同语义对照**：两套独立 `MotionApp` 同步执行 `SET_POSITION(+1.0 rad) → START → step×2 → GET_STATUS → 通信超时锁存 → 故障拒绝 START/改目标 → CLEAR_FAULT → 再 START → STOP`，状态机、目标、积分与输出电压逐拍一致，`GET_STATUS` 遥测在 CAN 1 mrad/1 mV 量化精度内吻合。
- **交叉编译检查**：`src/can_protocol.c` 与 `src/can_command.c` 均通过 `arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -fsyntax-only` 检查，**0 警告**。
- **首版边界**：至此 [project_scope.md](docs/project_scope.md) 约定的算法、状态机、UART、CAN 软件协议、STM32 板上闭环/时序/栈堆实测核心能力已齐备；真实电机、编码器、DRV8833 功率驱动与物理 CAN 收发器仍属后续硬件阶段。下一步可收尾 PC 一键回归入口（`V1-D01`）与求职展示材料整理。

## 2026-12-04：CAN 软件协议（方案 B）编解码核心验收通过

用户逐函数完成 [can_protocol.c](src/can_protocol.c) 全部 4 个核心函数（`pack_status_bits`、`unpack_status_bits`、`decode_command`、`encode_status`），按方案 B 实现 **1 字节位掩码（`state` 2 bit + `fault` 3 bit + `feedback_valid` 1 bit + 保留位 2 bit）+ 2 帧 8 字节状态短报文（`STATUS_1` / `STATUS_2`）**，以及按紧急度排序的 11 位标准 ID（`STOP` `0x100+node` 优先级最高）。

- 助手按授权补齐 `switch` 剩余两分支及遗漏的 `f1.data[0] = seq;`（消除 `-Wunused-parameter` 警告）和一处宏拼写，未改动核心编解码思路。
- 主机 C11 `-Wall -Wextra -Wpedantic` 构建 **0 警告**，`can_protocol_demo` **21/21 PASS**（退出码 0）；`arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -fsyntax-only` 交叉编译检查 **0 警告**。
- 当前为纯软件编解码离线验收，不含物理 CAN 外设/总线仲裁；下一步实现 CAN 命令分发并与 UART 做 `MotionApp` 同语义对照（收尾 `V1-N01`）。

## 2026-12-03：运行态/通信并行实板自动化验收与栈堆实测

新增终端自动化工具 [stm32_board_tool.py](tools/stm32_board_tool.py)（及离线自检 [check_stm32_board_tool.py](tools/check_stm32_board_tool.py)，13/13 离线通过），在无依赖下通过 OpenOCD/ARM GDB 与 Windows COM 口完成一站式烧录、调试读取和 UART 验收：

- **串口冒烟（`smoke`）**：4/4 通过（正常 `GET_STATUS`、4+4 分包、16 B 双帧连发、坏 CRC 拒绝与后续恢复）。[结果目录](output/board_acceptance/20261203_201125_smoke/summary.json)
- **位置闭环与故障恢复（`closed-loop`）**：11/11 通过（`+1 rad` 稳定 `7.727 s`、`−1 rad` 稳定 `8.727 s`、`STOP` 零输出、`5.50 s` 断联进入 `COMM_TIMEOUT` 锁存、故障时 `START` 拒绝、`CLEAR_FAULT` 回 `STOPPED`、再 `START` 与 `STOP`）。[验收摘要](output/board_acceptance/20261203_201135_closed-loop/summary.json) · [响应曲线](output/board_acceptance/20261203_201135_closed-loop/response.png)
- **65 s 运行+通信并发 DWT 时序与内存实测（`timing-load --inspect-after`）**：
  - `control_timing`：`ready=true`，`sample_count=6000`（`RUNNING=5257`、`STOPPED=743`、`FAULT=0`），`execution_overrun_count=0`。控制周期 `min=9737.736 us`、`mean=9999.957 us`、`max=10010.833 us`、`jitter_max=262.264 us`；执行耗时 `min=201.153 us`、`mean=369.278 us`（3.693%）、`max=784.389 us`（7.844%）。
  - `system_resources`（`update_count=156`）：FreeRTOS 堆峰值已用 `4208/8192 B`（51.37%，历史最小剩余 `3984 B`）；`ControlTask` 栈峰值 `732/2048 B`（35.74%，最小剩余 `1316 B`）；`UartTxTask` 栈峰值 `240/1024 B`（23.44%，最小剩余 `784 B`）；`tx_failure_count=0`。[时序摘要](output/board_acceptance/20261203_201223_timing-load/summary.json) · [GDB 快照](output/board_acceptance/20261203_201223_timing-load/inspect_after.json) · [并发响应图](output/board_acceptance/20261203_201223_timing-load/response.png)

当前仍采用板上软件电机模型与 5000 ms 保活窗口；真实电机、编码器、DRV8833 与物理 CAN 仍在后续范围。下一阶段进入 **CAN 软件协议（方案 B：1 字节位掩码 + 2 帧状态短报文）** 练习。

## 2026-12-01：DWT 停止态基线实测

首次 DWT 板上停止态基线已取得：6000 轮/5999 个周期，平均周期约 9999.966us、最大处理耗时 203.972us、处理耗时超预算计数 0。全部为 STOPPED，不代表运行中控制或通信负载时的性能。截图与转录见 docs/evidence/control_timing_stopped_20261201.png/.json。下一项检查栈和 FreeRTOS 堆余量。

## 2026-12-01：控制任务 DWT 计时实现（待板上读取）

已加入板上控制任务计时：复位后自动采集 6000 轮（约 60s），随后冻结 control_timing。通过 ST-Link 调试连续运行后暂停，查看 ready、sample_count、period_*_us、execution_*_us、jitter_max_us、execution_overrun_count 及各状态样本数；不改串口协议。此次 ARM Debug 构建通过，RAM 13864B、Flash 41192B；尚未烧录读取实测值。

## 2026-12-01：正向定位与手动串口阶段收尾

真实 UART 已接通板上软件电机模型的位置双环。本次 +1rad 记录包含运动收敛、到位保持与 STOP 后零输出。手动逐帧教学到此结束；后续串口作为工具使用，按需集中自动收发，下一阶段转向 FreeRTOS 时序与资源测量。

## 2026-12-01：负向定位过程记录

新日志records-2026-12-01-14-08-08包含有效负向定位过程：-1rad设定、START/STOP均ACK成功，5条STATUS显示位置-0.599756→-0.982530rad，速度和电压绝对值逐步减小。16帧长度/CRC均正确。曲线、CSV与分析已归档output；最终到位和完整动态性能尚未记录。

## 2026-11-30：有效状态采集与+1rad保持曲线

已解析records-2026-11-30-21-26-10.json：48帧长度/CRC有效，START成功，21条STATUS在约20.066s采样跨度内均为运行/无故障/反馈有效。实际目标为+1rad，反馈全程约0.999972761rad，本次记录是目标附近保持，不是-1rad反向阶跃。已保存原始日志、CSV、分析JSON及曲线到output；正式运动响应与时序验收仍待完成。

## 2026-11-30：反向实验日志诊断

已分析output/records-2026-11-30-20-36-10.json：40条记录长度与CRC均有效，18次设-1rad成功、1次START被拒绝、1次STOP成功；无GET_STATUS请求或STATUS回复。该次反向定位尚未验收，缺少反馈数据所以未生成运动曲线。解码CSV及分析JSON保存在output，下一轮自动发送须保留查询帧而非位置帧。

## 2026-11-30：慢速串口协议与闭环实操

通过computer-use在串口工具完成设位置、启动、查询、超时、显式清故障、再次启动和停止实操。为放慢教学，查询改1000ms，固件保活阈值从500ms改5000ms；用户协助烧录，控制算法未改。运行样本：目标1rad，反馈0.9999727607rad、速度0.0000136197rad/s、电压0.0000558401V；停止后state=STOPPED、fault=NONE、反馈有效、两电压为0。最终自动发送关闭，四条快捷命令已保存。此为板上软件模型演示，不是完整性能验收。

## 2026-11-30：板上闭环接入审查通过

用户已接入模型反馈、超时前置检查、应用控制step及模型推进。审查发现串口处理后复用了旧communication_ok，助手补充当前时间与看门狗重查，避免本轮有效请求已保活却被误判超时；反馈初值改为零。ARM Debug编译、链接通过：RAM 13752 B、Flash 39332 B。软件闭环接入完成，位置运动、停止、超时和恢复的实板结果仍待验证。

## 2026-11-30：查询链复盘与板上模型准备

用户反馈实板分包、两帧连续发送、坏CRC后恢复三项均无问题，按用户实测反馈记为通过，暂无新增原始日志。已添加src/motor_model.c/.h：沿用PC教学参数，10ms调用含十个1ms显式Euler小步；已通过独立数值对照和ARM编译。ControlTask尚未调用模型，下一练习由用户接入模型反馈、周期控制和超时保护。

## 2026-11-30：首次真实UART查询成功

用户烧录后提供实板串口截图：GET_STATUS请求8字节，收到31字节STATUS；序号2A匹配，停止/无故障/反馈无效，CRC F0 DB经独立计算一致。首次真实查询往返成功；最初无应答因工具按ASCII发送23字符，改HEX后恢复。分包、连帧、坏CRC恢复和持续运行仍待实测。

截图见[首次实板应答](docs/evidence/uart_get_status_board_20261130.png)。

## 2026-11-30：ControlTask接通与ARM构建

ControlTask已接通RX逐字节读取、UartService请求处理与应答队列；双层循环每轮最多处理128字节，延时位于内层循环外。最新用户保存版本的循环括号正确，本轮仅整理缩进。ARM Debug增量构建及链接通过，链接报告RAM 13752 B、Flash 38092 B；尚未烧录、未完成真实UART收发，下一步GET_STATUS上板往返。

## 2026-11-29：TX队列与发送任务审查

TX帧队列和StartUartTxTask已完成代码审查：队列按值保存整帧，发送任务阻塞取帧、检查长度并等待DMA发送完成。已补充队列及两个任务的创建失败检查。ControlTask仍为空循环，下一步接收字节、调用服务并将应答入队。本轮未编译、未新增模拟脚本、未烧录或验证真实UART。

> 协作约定：一次给齐完整练习的任务范围、详细实现步骤和验收方法，用户集中实现后统一检查；遇到疑难点细化讲解，保持完整任务范围。讲函数时按用途、输入、输出、处理过程和调用关系连贯说明。重复基础工作由助手按授权完成，核心学习逻辑由用户编写。阶段验收通过并更新复盘文档后，助手直接安排下一阶段练习。

目标：手写可迁移的 C 位置/速度控制模块，后续接入 STM32、FreeRTOS 和 CAN。

## 2026-11-29：收发适配初版与下一步

start/read/send和两个HAL回调的初版代码均已完成软件审查；send保留用户实现，仅移除过期TODO注释。当时任务仍为空循环；最新TX任务进度见上方记录，ControlTask仍待接入，真实UART尚未验证。[本轮记录](docs/evidence/uart_send_review_20261129.json)。

按用户最新约定：常规练习以代码审查为主，不再每轮新增模拟场景脚本；运行验证集中在实际集成、上板联调和既定验收阶段。每阶段复盘继续记录实际证据与未验证边界。

## 2026-11-29：RX接收回调边界修正

用户完成RX回调后，按明确授权修复尾部长度为0时遗漏头部的问题：头部复制独立于尾部长度判断，只在未溢出时执行。保留先尾后头、单段失败锁存和统一调度收尾，调用保持单行。13个主机模拟场景通过；真实HAL/DMA中断时序未测，send/TX回调与任务连接仍待实现。下一函数为HAL_UART_TxCpltCallback。[本轮证据](docs/evidence/uart_rx_callback_review_20261129.json)。

## 2026-11-28：UART非阻塞读取函数审查

uart_transport_read按用户实现保留参数/通道检查、非阻塞读取及真实数量返回；只删除重复参数检查、更新注释和等价整理。多参数函数调用按用户要求保持一行，逗号后加空格，后续示例沿用。当前仍按一个函数一次完成；下一项为RX事件回调，send/TX回调和任务连接未实现，没有实板收发结论。[本轮证据](docs/evidence/uart_transport_read_review_20261128.json)。

## 2026-11-28：UART初始化函数审查

本UART适配阶段按用户最新要求，一次实现和检查一个函数。uart_transport_start已修正成功路径误释放资源，以及DMA启动失败时未先中止接收的问题；8个主机模拟生命周期场景通过，ARM编译检查通过。read/send和两个回调仍为占位，任务尚未调用start，真实收发与运行时资源待测；模拟检查不计入旧395项主机核心回归。下一函数为非阻塞uart_transport_read。[证据](docs/evidence/uart_transport_start_review_20261128.json)。

## 2026-11-25：CubeMX工程生成及固件链接完成

实际工程位于 `firmware/PID_Motor_ContolSystem`，沿用用户命名，无需改名或重新生成。已检查C8的64KB Flash/20KB RAM、72MHz时钟、HAL TIM4/RTOS SysTick、USART2 PA2/PA3、RX Circular DMA6/TX Normal DMA7、中断优先级5、8192字节RTOS堆及2048/1024字节业务任务栈。

七个已有核心模块已接入ARM固件CMake；新增uart_transport.c/.h仅为下一练习的接口和TODO骨架，两个任务仍是生成的空循环。Debug/Release均编译链接成功。当前Debug：RAM13,472B（65.78%）、Flash21,588B（32.94%）；Release：RAM13,472B、Flash12,584B（19.20%）。链接器会移除未调用代码，不能把这些数字当作完整业务运行后的占用。

当前还没有烧录、真实UART应答或FreeRTOS周期实测。下一练习直接接真实DMA收发，完整步骤见[UART实板练习](docs/stm32_uart_transport.md)，构建证据见[记录](docs/evidence/stm32_generated_review_20261125.json)。

## 当前目录（2026-11-19 整理）

~~~text
src/
  speed_controller.c / .h     速度 P、I、PI、抗饱和、速度及电压限幅
  position_controller.c / .h  位置 P 与位置双环组合控制器
  motion_app.c / .h           应用状态；目标设置、启停、周期执行与显式故障恢复
tests/
  speed_p_demo.c
  voltage_limit_demo.c
  speed_i_demo.c
  speed_pi_demo.c
  speed_pi_aw_demo.c
  position_p_demo.c
  position_controller_demo.c
  motion_app_demo.c
sim/                         模型、闭环仿真与 Python 检查
  motion_app_demo.py          首个应用动态 demo：启动、停止、再启动
  check_motion_app_demo.py    demo 的自动检查与故意损坏数据验证
docs/                        架构、开发记录、测试证据与复盘
~~~

十个算法函数的名称、参数、计算步骤和结构体布局保留，按位置/速度职责合并。原七个 demo 目标和 Python 动态库目标 speed_p_controller 保留；在 CLion 重新加载 CMake 后继续选择原目标。下面保留学习顺序，源文件路径已对应当前布局；历史文档和证据中的旧路径以当时版本为准。

本轮七个 C demo 共 114 项检查通过，输出与整理前逐字相同；模型 6 项、位置 17 项测试通过，速度 P/PI/抗饱和脚本及应用初始化/停止兼容性检查通过。详情见 [目录整理验证](docs/test_report.md#2026-11-19算法模块合并与目录整理)。

## 首版边界（2026-11-18 已确认，尚未整体验收）

完整约定见 [首版范围与验收](docs/project_scope.md)。

- 单轴位置 P + 速度抗饱和 PI，位置目标可修改，含限速、限压。
- PC 教学模型验证闭环；STM32 轻量模型产生反馈，FreeRTOS 周期运行，UART 实际传命令/状态。
- 停止/运行/故障三状态；停止与故障输出置零、清积分，清故障后仍需再次启动。
- 自定义统一命令语义；UART 含边界、长度、校验和应答，CAN 仅映射、C 编解码及离线验证。
- PC 一键回归，板上人工烧录启动后脚本验收；交付命令行、离线图、原始数据、报告和复盘。
- 20–30 小时是目标，允许延期，全部已选功能与验收要求保留。真实电机、物理 CAN、标准工业协议栈、速度模式、轨迹规划和实时界面后置。

## 位置自动回归工具（2026-11-19）

新增 sim/closed_loop_position.py 与 sim/check_closed_loop_position.py，直接调用 C 位置控制器，不在 Python 重写控制算法；工具首次搭建时未修改 C 源码，随后完成的初始化修复见下文。

在项目根目录运行：

~~~powershell
.\.venv\Scripts\python.exe sim\closed_loop_position.py
.\.venv\Scripts\python.exe sim\closed_loop_position.py --all
.\.venv\Scripts\python.exe sim\check_closed_loop_position.py
~~~

第一条运行 +1 rad 定位；第二条运行全部六个动态工况；第三条当前运行 17 项工具/接口检查（包含六工况的自动回归）。结果写入新建的 output/position/<UTC时间戳>/，含 CSV、PNG、summary.json；显式 --output-dir 也必须使用新目录，避免覆盖已有结果。

工具首次验收时，9/9 项检查与六个动态工况通过；当时 position_controller_demo 为 64 PASS、6 FAIL，第二拍错误地复用了第一拍预期。该历史证据保留；下文记录本轮修复及最新结果。

工具首次验收证据见 [位置回归报告](docs/test_report.md#2026-11-19常驻位置回归工具与本轮实跑)。当前 init/update 的入口与可见结果有限性检查、失败保留状态已完成本机验证；下一项为应用状态机。

## 初始化校验与测试入口修复（2026-11-19）

position_controller_init 先拒绝空指针、六字段中的 NaN/正负无穷、负增益/负限幅及非正周期，再复制配置并清零积分。失败不修改旧配置或积分；零增益、零限幅允许。校验放在模块入口，所有调用方共同使用。

同时修复 demo 中放错位置的校验、赋值/比较混淆、未完成条件、config 作用域及第二拍预期值。实际隔离构建无警告；七个 C demo 共 114 项检查通过，位置脚本 12 项测试通过（含六个动态工况）。新增原生 C 初始化检查覆盖 25 组非法配置、3 组空指针和 8 组合法配置。

[初始化修复与证据](docs/test_report.md#2026-11-19初始化校验与测试入口修复)。本轮按用户授权修正初始化及测试，update 控制逻辑保持原样，整个首版尚未验收。

## 已实现基础与历史验证（2026-11-18）

- 已实现速度 P/I/PI、抗饱和、电压限幅、位置 P、速度限幅和组合控制器；当前版本仍需持续回归。
- 最近一次归档完整回归为 81 项通过，针对当时三条独立单拍案例，位置组合为 37 项。入口后来加入连续两拍检查，不能沿用旧记录宣称最新版本全部通过；本轮范围确认未重跑测试。
- 已有速度模型与历史位置模型记录，位置汇总/图已归档；常驻位置入口与新场景自动验收仍待整理。
- 下一步收尾少量跨拍/reset/快照/异常检查，转向自动性质和位置场景回归，再推进状态机、通信及板上运行。
- STM32、FreeRTOS、UART/CAN 首版功能尚未整体验收，真实电机不属于首版必达范围。

曲线均来自教学模型，不是现有 130 马达的测量数据。单拍函数检查、动态模型结果和真实硬件性能分别记录。下面各节保留教学顺序，NAN 占位提示描述当时的起始状态；最新功能状态以本节和测试报告为准。

## 复盘文档与阶段收尾

[架构](docs/architecture.md) · [硬件](docs/hardware.md) · [开发日志](docs/development_log.md) · [设计决策](docs/design_decisions.md) · [测试报告](docs/test_report.md) · [面试笔记](docs/interview_notes.md)

每阶段完成时同步更新开发日志、设计决策、测试证据和面试复盘；README、架构和硬件说明按实际变化更新。记录已完成、实际验证、限制和下一步，再进入下一阶段。

## 运行第一节

在本项目根目录的 PowerShell 中执行：

```powershell
.\.venv\Scripts\python.exe sim\open_loop.py
```

无需激活环境。打开 `output/open_loop.png`，原始数据在 `output/open_loop.csv`。重复运行会覆盖这两个结果文件；修改前可自行保存有意义的实验结果。

如换一台电脑，先创建本项目独立环境，再运行：

```powershell
python -m venv --system-site-packages .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

本机复用已有 NumPy，绘图库安装在项目 `.venv` 中；不向全局 Python 安装或升级包。`--system-site-packages` 表示可读取已有全局包，因此这不是完全隔离的依赖环境。

模型检查：

```powershell
.\.venv\Scripts\python.exe sim\check_model.py
```

## 这一节只读三个位置

1. `sim/open_loop.py` 顶部：输入电压、阶跃时刻、模拟总时长、积分步长。
2. `main()` 中的 `motor.step(voltage_v, MODEL_STEP_S)`：给模型一个输入，推进一个模拟时间步。
3. `sim/motor_model.py` 的 `MotorState`：电流 A、速度 rad/s、累计位置 rad。

先看 0.5 s 时电压从 0 跳到 6 V 后，速度和位置分别怎样变化。
本节唯一修改练习：将 `INPUT_VOLTAGE_V = 6.0` 改为 `3.0`，重新运行并比较稳定速度及位置曲线的斜率。暂时不修改模型和步长。

`MODEL_STEP_S = 0.001` 是模型积分步长，不是 Windows 实时周期，也还不是未来 C 控制器的采样周期。程序不等待真实的 5 秒。

## 文件与后续顺序

| 文件 | 用途 |
| --- | --- |
| src/speed_controller.c/.h | 速度 P、I、PI、抗饱和、速度/电压限幅，含 SpeedI 类型和单位约定 |
| src/position_controller.c/.h | 位置 P、位置双环组合、初始化/reset 和本拍快照 |
| src/motion_app.c/.h | 应用状态与执行输出；启停、目标、周期控制、故障锁定与显式恢复 |
| tests/*_demo.c | 八个 C 检查入口，包含应用启停、故障与恢复回归 |
| CMakeLists.txt | C11 构建、公共头文件路径、七个 demo 及 Python 所需共享库 |
| sim/motor_model.py、sim/open_loop.py | 教学电机模型、RK4 与开环实验 |
| sim/closed_loop_*.py | P、PI、抗饱和和位置闭环，调用同一套 C 算法 |
| sim/check_*.py | 模型、接口、状态连续性、异常输入和动态场景检查 |
| docs/architecture.md、docs/design_decisions.md | 职责、依赖及技术取舍 |
| docs/development_log.md、docs/test_report.md | 实际开发记录与可复现验证证据 |
| docs/hardware.md、docs/interview_notes.md | 硬件边界与项目复盘 |

后续按首版范围约定，先整理自动位置回归，再推进状态机、UART/CAN 软件协议和 STM32/FreeRTOS 板上模型。真实电机与物理 CAN 后置。核心控制逻辑由用户主导，助手按授权补充工具、重复检查和审查。

## 第二节：在 CLion 中编写 C 比例项

用 CLion 打开本项目根目录，加载根目录 `CMakeLists.txt`。使用已有的本机 **MinGW** 工具链，选择并运行 **speed_p_demo**。本练习生成 Windows 程序，不使用 STM32 的 ARM 编译器。

第一次运行会显示 `NOT IMPLEMENTED` 并以代码 2 退出。这是预留练习的正常结果：工程能构建和启动，但你的比例项尚未实现，不应显示通过。

现在只修改 `src/speed_controller.c` 中的 `speed_p_output()` 函数体：

- 输入：目标速度、实际速度，单位 rad/s；比例系数 `kp`，单位 V/(rad/s)。
- 速度误差的顺序是“目标减实际”，需要保留正负号。
- 返回本次比例项输出，单位 V，即 `kp` 与速度误差的乘积。
- 这是比例项本身，不是在旧电压上累加，也不是 PWM 占空比。本节不加入积分、限幅或硬件操作。
- 替换占位函数体，保存后运行。三个固定检查分别覆盖偏慢、偏快、速度相等；全部正确时返回代码 0。
- 速度误差为零时比例项为零，不表示未来 PI 控制器的总输出必然为零。

你保存后告诉助手“写好了”，助手直接读取项目文件并审查，不需要复制代码或发截图。

此入口只检查纯 C 函数，目前不与 Python 电机模型联动；通过后再逐步接入反馈仿真。

第二节实际状态：用户已完成 `speed_p_output()`，三种固定输入检查均已通过。上面的未实现提示仅描述初始占位阶段。

## 第三节：让 C 比例项驱动仿真电机

在项目根目录的 CLion 终端运行：

```powershell
.\.venv\Scripts\python.exe sim\closed_loop_p.py --kp 2
```

脚本每次先构建 `speed_p_controller` 动态库，再通过 Python 标准库 `ctypes` 调用你的 `speed_p_output()`。没有在 Python 重新实现 P 算法，也不需要新安装依赖。构建使用根目录已有的 `build/CMakeCache.txt`；与 CLion 默认的 `cmake-build-debug` 分别存放产物，但读取同一份 C 源文件。

数据流：读取模型速度 -> 调用 C 函数得到电压 -> 保持输出并推进模型 -> 再读取速度。目标在 0.5 s 从 0 变为 1 rad/s，总模拟时间 5 s。

- 模型步长：1 ms，更新电流、速度、位置。
- 控制周期：10 ms，每 10 个模型步调用一次 C 函数，其余步保持上次电压。
- 两者都是模拟时间，不是 Windows 实时调度测量。
- 反馈是理想速度；不指定 `--voltage-limit` 时电压无限幅。本节先比较 Kp=2、4、6，限幅用法见第四节。

本次输出：`output/closed_loop_p_kp2.png` 和同名 CSV。不同 Kp 的结果使用不同文件名，相同 Kp 重跑会覆盖该组结果，不覆盖原开环数据。

对照运行：

```powershell
.\.venv\Scripts\python.exe sim\closed_loop_p.py --kp 4
```

曲线从上到下：目标/实际速度、速度误差、控制电压。先观察实际速度是否收敛，再观察最终误差是否为零；不要把存在误差直接等同于不稳定。

闭环辅助工具检查：

```powershell
.\.venv\Scripts\python.exe sim\check_closed_loop_p.py
```

CSV 中 `control_tick=1` 表示该时刻调用 C 控制器；每行电压作用于接下来的模型区间。末行仅记录状态与当时计算的命令，没有后续模型步。

## 第四节：由用户实现独立电压限幅

用户已完成 Kp=6、20 的无电压限幅实验。Kp=20 的峰值约 1.0254 rad/s，最终速度约 0.8299 rad/s，初始请求电压 20 V。这些结果保留作限幅实验的对照。

本节模拟输出范围暂定 -6 V 到 +6 V；它是教学执行器设置，不是对已有 130 马达额定电压的确认。

在 CLion 中等待 CMake 重新加载，运行目标选择 **voltage_limit_demo**。只修改 `src/speed_controller.c` 的函数体：

```c
float voltage_limit(float requested_v, float lower_v, float upper_v);
```

三个参数是请求电压、下界、上界；返回实际允许施加的电压。假定输入为有限数且下界不大于上界：请求超过上界时返回上界，低于下界时返回下界，范围内则保持原值。相等边界也属于有效输入。参数给定的边界不能写死成 6 V。

起始占位函数返回 NAN，因此运行时显示 NOT IMPLEMENTED 并退出代码 2。完成后应有 8 项 PASS，覆盖正负超限、范围内、两端边界、零、非对称区间和上下界相等。

第四节实际状态：用户已完成 `voltage_limit()`，8 项固定输入检查全部通过，退出代码 0。上述占位提示仅描述初始练习阶段。两个用户 C 函数均保持原样，已接入仿真：

```text
目标/速度 -> C 比例项 -> 请求电压 -> C 限幅 -> 实际电压 -> 电机模型
```

在项目根目录运行：

```powershell
.\.venv\Scripts\python.exe sim\closed_loop_p.py --kp 20 --voltage-limit 6
```

结果保存为 `output/closed_loop_p_kp20_limit6.csv` 及同名 PNG，不覆盖原来的无限幅组。相同参数重跑会覆盖同名结果。省略 `--voltage-limit` 可复现无限幅条件；参数必须为有限的非负数，0 表示没有可施加的电压。

CSV 中 `requested_voltage_v` 是 C 比例项请求，原字段 `voltage_v` 是经过限幅后实际交给模型的电压；`saturated=1` 表示二者不同。控制周期仍为 10 ms，模型步长仍为 1 ms。

本次 +/-6 V 仿真得到：初始请求 20 V、实际 6 V；峰值约 0.9000 rad/s，最终约 0.8299 rad/s。它仍高于自身最终值，但没有越过 1 rad/s 目标。限幅不等于电流保护、斜坡或完整安全停机，也不保证消除超调或稳态误差。

## 第五节：由用户实现带状态的积分累加器

在 CLion 中等待 CMake 重新加载，运行目标选择 **speed_i_demo**。打开 `src/speed_controller.h` 理解接口，再只修改 `src/speed_controller.c` 的 `speed_i_update()` 函数体。

```c
typedef struct {
    float integral_v;
} SpeedI;

float speed_i_update(SpeedI *state, float error_rad_s, float ki, float dt_s);
```

- `SpeedI` 保存已累计的积分输出，单位 V。保存的是乘过 Ki 的输出，不是尚未乘 Ki 的误差积分。
- `state` 指向调用方持有的对象；`state->integral_v` 是该对象的实际成员。需要更新这个成员，并返回更新后的值。
- `error_rad_s` 已经是目标减实际，单位 rad/s；`ki` 单位 V/rad；`dt_s` 是本次控制周期，单位 s。
- 更新规则为 `本次积分输出 = 上次积分输出 + Ki × 本次误差 × dt`。本次以矩形近似计算积分。
- 零误差时保存旧输出；Ki=0 时也只停止累加，不自动清掉已有输出。停止控制时如何复位由后续业务流程明确处理。
- 本节约定状态指针有效、对象已初始化、数据有限、Ki 非负、dt 为正；仅由一个调用方顺序更新。本节不增加运行时参数检查、限幅或抗积分饱和。

调用方在多次调用之前创建状态一次，例如检查入口中的 `SpeedI first = {.integral_v = 0.0f};`；函数内通过指针更新它。普通局部变量只要生命周期覆盖这些调用，就能保存状态，不要求使用 static 或动态内存。不要在每次更新前重新清零，也不要在函数内建立所有实例共用的静态累加器。

先替换占位函数体中的 `(void)` 行和 `return NAN;`，写出“计算增量、更新成员、返回更新后的值”。没有实现时运行会显示 NOT IMPLEMENTED，并以代码 2 退出；这说明骨架已启动，不是功能通过。

检查入口依次运行：

| 次数 | 状态 | 误差 rad/s | Ki V/rad | dt s | 更新后积分输出 V |
| ---: | --- | ---: | ---: | ---: | ---: |
| 1 | first，初值 0 | 0.2 | 2 | 0.01 | 0.004 |
| 2 | first | 0.2 | 2 | 0.01 | 0.008 |
| 3 | first | 0 | 2 | 0.01 | 0.008 |
| 4 | first | -0.1 | 2 | 0.01 | 0.006 |
| 5 | first | 0.2 | 0 | 0.01 | 0.006 |
| 6 | first | 0.2 | 2 | 0.02 | 0.014 |
| 7 | second，初值 1.5 | -0.25 | 4 | 0.02 | 1.480 |
| 8 | first | 0 | 2 | 0.01 | 0.014 |

每次都同时检查返回值、对象中保存的成员，以及另一个实例未被修改。全部正确时显示 8 项 PASS 并返回代码 0。

这些是人为构造的函数输入，不能解释为闭环性能数据。函数完成后告诉助手“写好了”，助手直接读取和编译检查。

第五节实际状态：用户已完成 `speed_i_update()`；实际构建运行后 8 项检查全部 PASS，退出代码 0。保存状态、零误差保持、Ki=0 保持及实例隔离均正确，用户实现保留原样。第五节验收时尚未接入模型，第七节完成接入。

## 第六节：由用户组合已有 P 和 I

在 CLion 中选择运行目标 **speed_pi_demo**。只修改 `src/speed_controller.c` 的 `speed_pi_update()` 函数体：

```c
float speed_pi_update(SpeedI *integrator, float target_rad_s, float measured_rad_s,
                      float kp, float ki, float dt_s);
```

`integrator` 仍指向原来的独立积分状态，不创建新的状态类型。其余参数分别为目标速度、测量速度、比例系数、积分系数和本次控制周期；采用已有单位与输入前提。

本节练习重点是模块调用和组合：

1. 得到目标减实际的速度误差，供积分函数使用。
2. 调用已完成的 `speed_p_output()`，取得本次 P 电压。
3. 将传入的状态指针、误差、Ki 和 dt 交给 `speed_i_update()`；每次 PI 调用只更新一次积分。
4. 返回 P 与本次更新后 I 的和，单位 V。

复用已有函数，不在组合层复制它们的公式；不清零传入状态。返回值是未限幅请求，后续调用方再通过 `voltage_limit()` 得到实际电压。函数内部不进行电机模型、打印或文件操作。

例如初始积分为零，目标 1 rad/s、测量 0.8 rad/s，Kp=2、Ki=2、dt=0.01 s：本次 P 为 0.4 V，更新后 I 为 0.004 V，总请求为 0.404 V。相同输入再调用一次，总请求变为 0.408 V。随后速度恰好等于目标时，P 为零，但总请求仍有保存的 I。

起始 NAN 占位体返回代码 2。完成后应有 8 项 PASS，覆盖组合结果、连续累计、零误差、负误差、Ki=0 与非零初值、实例隔离、未限幅请求、不同 Ki/dt 的参数传递。每次同时核对总请求和保存的 I，允许绝对误差为 1e-5 V。

第六节实际状态：用户已完成组合函数；实际运行 `speed_pi_demo`，8 项检查全部 PASS，退出代码 0。用户截图当时选择的是 `speed_p_demo`，所以截图中的三项检查只代表 P；助手已直接构建运行正确的 PI 目标。组合函数保留原样，后续接入见第七节。

## 第七节：完整 C PI 的模型闭环

在项目根目录的 CLion 终端运行：

```powershell
.\.venv\Scripts\python.exe sim\closed_loop_pi.py --kp 2 --ki 8 --voltage-limit 6
```

脚本先构建包含用户 P、I、PI 和限幅函数的 DLL，通过 ctypes 传入原 `SpeedI` 的单 float 状态结构。每次仿真单独创建并清零状态，按原来的 10 ms 控制周期更新一次 PI，用实际限幅电压以 1 ms 步长推进原电机模型。

P、I 的更新和求和均由用户 C 函数执行。Python 复用原速度闭环的时间网格、输出保持和模型推进逻辑，仅调用、记录和绘图；记录 P 分量时可额外调用无状态 P 函数，不能再次调用会累计状态的 PI 函数。

输出文件为 `output/closed_loop_pi_kp2_ki8_limit6.csv` 和同名 PNG。文件名包含 Kp、Ki 和电压上限，不覆盖既有 P 组；相同参数重跑会覆盖本组。

CSV 保留原前 11 列的含义，再增加 `ki`、`p_voltage_v`、`i_voltage_v` 和 `p_reference_speed_rad_s`。最后一列来自同模型、同 Kp、同电压限幅、同零初值条件下独立运行的纯 P 对照。图从上到下是速度对照、误差对照、P/I 分量、请求/实际电压。

第一组参数 Kp=2、Ki=8、限幅 +/-6 V，沿用 0.5 s 时目标从 0 变为 1 rad/s、总模拟 5 s 的条件，得到：

- 纯 P 对照的最终速度约 0.327868864 rad/s。
- PI 的最终速度约 0.999975648 rad/s，误差约 0.000024352 rad/s。
- 最终 P 项约 0.000048757 V，I 项约 4.099918842 V，实际总电压约 4.099967480 V。
- 本组饱和控制时刻数为 0，未观察到超过目标的采样速度；不能推广为任意参数下无超调。

这是用于理解积分作用的首组教学参数，不是整定最优结果。5 s 末误差接近零，不表述为有限时刻严格等于零。该模型零负载下维持 1 rad/s 需要 4.1 V，与本次 I 输出接近。

辅助检查：

```powershell
.\.venv\Scripts\python.exe sim\check_closed_loop_pi.py
```

Ki=0 且初始积分为零时，PI 应退化为纯 P。检查还覆盖重新仿真时状态清零、控制间隔内 P/I/实际电压保持，以及 +/-1 V、0 V 能力边界。当前没有抗积分饱和，持续饱和时积分继续增长；后续单独学习和处理。

## 第八节：候选状态与条件积分

在 CLion 中选择 **speed_pi_aw_demo**，只修改 `src/speed_controller.c` 的 `speed_pi_aw_update()` 函数体。普通 PI 保留，用于后续对照。

```c
float speed_pi_aw_update(SpeedI *integrator, float target_rad_s, float measured_rad_s,
                         float kp, float ki, float dt_s,
                         float lower_v, float upper_v);
```

前六个参数沿用普通 PI；新增两个参数是本次执行器允许的实际电压下界、上界，单位 V。指针有效且已初始化，输入有限，Kp/Ki 非负、dt 为正、下界不大于上界。本节检查入口提供满足前提的输入，不增加参数验证逻辑。

控制器需要知道执行器约束，才能决定积分能否继续增长。约束比较的是 P+I 的总请求，因此判断位于 PI 组合层；P 和基础 I 函数保留原接口。

本节先试算、再决定是否保存：

1. 计算本次误差和 P 输出。
2. 用 `SpeedI candidate = *integrator;` 复制真实状态。candidate 是独立结构体对象，不是另一个指向真实状态的指针。
3. 将 `&candidate` 传给已有 `speed_i_update()`，在副本上计算一次候选积分。真实状态此时仍保留旧值。
4. 计算 P 与候选 I 之和，用它判断本次积分是否允许保存。
5. 允许时把副本保存回真实对象；拒绝时保持真实对象不变。
6. 返回 P 与最终真实 I 之和。返回值仍为未限幅请求，调用方之后继续使用 `voltage_limit()`。

也可以在副本上调用已有 `speed_pi_update()` 一次，复用整个普通 PI 组合。这种写法中，函数返回值是候选 P+I 总请求，而 `candidate.integral_v` 才是候选 I。练习目标已补充 `speed_controller.c` 的构建依赖；包含函数声明头文件并不等于已链接其实现。

本节规则：

| 候选请求 | 误差方向 | 保存候选 I |
| --- | --- | --- |
| 严格大于上界 | 正 | 否 |
| 严格小于下界 | 负 | 否 |
| 超上界但误差为负，或低于下界但误差为正 | 帮助退出饱和 | 是 |
| 其他情况，包括恰好等于边界 | — | 是 |

保存回真实对象可使用结构体赋值 `*integrator = candidate;`。候选 I 不获接受时，返回值也必须使用保留下来的真实 I，不能返回已经被拒绝的候选总请求。

例如当前误差为 1 rad/s，Kp=2、Ki=8、dt=0.01 s、旧 I=0、上界 1 V：P 为 2 V，候选 I 为 0.08 V，候选总请求为 2.08 V；正误差继续推动上限饱和，所以不保存候选 I。真实 I 仍为 0，最终请求为 2 V，之后由独立限幅得到实际 1 V。

反方向的例子：旧 I=3 V，P=-0.5 V，本次积分增量为 -0.25 V；候选 I=2.75 V，候选请求=2.25 V。虽然仍超过 1 V 上限，但负误差正在减少过量积分，应允许保存。

这里采用拒绝整次积分增量的简单离散策略，没有将 I 截断到刚好填满边界。某次候选请求刚越界被拒绝后，最终请求可能留在界内；这不属于本节实现错误，也不代表该策略最优。

12 项检查同时核对返回请求与保存的积分值，覆盖界内接受、上下界越界拒绝、P 单独超限、上下饱和回退、恰好等于边界、零误差、Ki=0、非对称边界和相等边界。部分人工检查使用 dt=0.25 s 便于手算，不更改模型中 10 ms 的控制周期。

占位体返回 NAN，初始阶段运行报告 NOT IMPLEMENTED、退出代码 2。第八节实际状态：用户已修正并完成条件积分函数，12 项检查全部 PASS，退出代码 0。拒绝时保持旧 I，接受时保存副本，两条路径都返回 P 加真实 I；源代码保留原样。模型接入见第九节。

## 第九节：持续饱和与目标归零的恢复对照

在项目根目录运行：

```powershell
.\.venv\Scripts\python.exe sim\closed_loop_pi_aw.py --kp 2 --ki 8 --voltage-limit 1
```

一次生成两组普通 PI/条件积分的对照 CSV 与 PNG，保留所有旧文件；相同参数重跑会覆盖这两组同名结果：

- `output/closed_loop_pi_aw_hold_kp2_ki8_limit1.*`：0.5 s 目标从 0 变为 1 rad/s，计算至 5 s，持续 +/-1 V 限幅。
- `output/closed_loop_pi_aw_recovery_kp2_ki8_limit1.*`：同样启动，5 s 时目标降为 0，计算至 25 s，限幅始终为 +/-1 V。

控制周期仍为 10 ms，模型步长仍为 1 ms；时长都是模拟时间。每组控制器使用独立的零初始状态和同一个模型参数。C 执行 PI/条件积分及输出限幅，Python 记录与绘图，不替代控制算法。

CSV 的 `pi_` 与 `aw_` 列分别表示普通 PI 和条件积分；记录速度、误差、P、I、请求和实际电压、饱和标志。图从上到下显示速度、I、请求电压和实际电压。新时序参数是可选的，原 P/PI 入口默认仍保持 5 s、仅有上升阶跃。

本组持续饱和到 5 s：两者速度相同，均约 0.243902436 rad/s；普通 PI 的 I 约 27.955989838 V，条件积分的 I 为 0。抗积分饱和没有改变执行器能力，只防止了本组无效积分积累。

恢复组的测量定义与结果：

| 指标，均从 5 s 目标归零起计 | 普通 PI | 条件积分 |
| --- | ---: | ---: |
| 第一次实际电压低于 +1 V 的延迟 | 13.530 s | 0 s |
| 进入并在记录余下时间保持速度 +/-0.01 rad/s 的延迟 | 15.305 s | 1.689 s |
| 目标归零当次实际电压 | +1 V | -0.507317066 V |

条件积分在目标归零当次退出正向上限饱和，并非速度瞬间为零。本组在 5.698 s 出现约 -0.055206706 rad/s 的反向最低速度，之后于 6.689 s 进入上述速度带并保持到 25 s。普通 PI 于 18.530 s 才退出正向上限饱和，20.305 s 进入并保持速度带。

这里测试的是目标速度归零后的闭环恢复，驱动仍按 PI 输出工作；没有实现驱动禁用、急停或完整停止状态机。不对 0 目标计算相对目标的超调百分比。当前不是最优整定，也不代表真实硬件性能。

自检：

```powershell
.\.venv\Scripts\python.exe sim\check_closed_loop_pi_aw.py
```

用户已完成 Ki=4 对照。当前工况条件积分的反向最低速度由 -0.055206706 减小为 -0.031474132 rad/s，目标归零后的速度带恢复时间由 1.689 增至 2.329 s。减少反向幅度与缩短恢复时间是不同指标，完整数据见测试报告。

## 第十节：位置 P 外环的函数级练习

位置外环根据位置误差给出目标速度，已有速度内环再根据速度误差给出请求电压。第一步只实现前半段，不直接给位置误差乘出电压。

在 CLion 中重新加载 CMake，选择 `position_p_demo`。只修改 `src/position_controller.c` 的函数体：

```c
float position_p_output(float target_position_rad, float measured_position_rad,
                        float kp_position_per_s);
```

输入是目标位置、反馈位置（均为带符号累计 rad）和位置比例增益（1/s）；输出是未限幅的目标速度 rad/s。计算目标减反馈的位置误差，再乘位置增益。接近目标时目标速度自然变小，越过目标时输出变负。不要取绝对值或将角度对 2*pi 取模。

本函数没有状态，不接收 dt、不更新速度 PI 的积分、不读写电机。后续集成时在外环输出之后增加独立的目标速度限幅，再传给速度 PI；电压限幅仍位于内环之后，两者单位不同。

五项检查覆盖目标在前方、越过目标、到达目标、零增益及累计角度超过一圈。前两项为目标 1 rad、反馈 0.2/1.2 rad、增益 2 1/s，期望目标速度分别为 1.6/-0.4 rad/s。

占位体返回 NAN，运行提示 NOT IMPLEMENTED 并退出 2 是预期状态；用户完成后应五项 PASS、退出 0。这仅证明函数计算满足所列输入，不证明位置闭环稳定。

## 第十一节：位置组合与表驱动检查（2026-11-18）

位置 P 已由用户完成，position_p_demo 的五项检查通过。位置控制器复用速度限幅、速度抗饱和 PI 和电压限幅，公开配置、状态和本拍快照接口。

CLion 重载 CMake 后运行 position_controller_demo。当前数组含三条独立案例：正常正向计算、目标 2.3 rad 与反馈 0.3 rad 的正向速度限幅，以及同输入下电压上限降为 1 V 的抗饱和工况。三条案例通过共用 for 循环执行，新增同类场景只增加数据；循环内部每条重新初始化，不用于验证连续第二拍。

该入口检查初始化清零、各案例 init/update 返回值、八个浮点输出和两个布尔标志，共 37 项。当前全部七个本机目标合计 81 项检查通过；speed_p_controller 是共享库，不计入可执行 demo 数量。

正向电压饱和案例已通过，后续测试跨拍积分、reset、快照和异常路径。历史模型曲线及判据见测试报告；本机 PASS 不替代模型稳定性、实时性或硬件验收。

## update 本拍结果校验（2026-11-19）

用户完成空指针/输入检查、积分副本试算及最后保存的框架；助手按授权补齐八个浮点结果的 isfinite 检查，移除零输入拒绝条件并简化冗余比较。失败保留整个旧控制器与 output，位置/速度允许零和负数。控制器须已成功初始化，配置通过 init 设置。

隔离构建无警告；七个 C demo 共 114 项检查通过，位置脚本 17 项测试通过，含六个动态工况。新增检查覆盖空指针、非有限输入/旧积分、有限数运算溢出、零/负输入和异常后的正常续算。[本节测试报告](docs/test_report.md#2026-11-19update本拍结果校验)。应用故障状态机与板上部分仍待实现。

## 应用初始化与停止的正式检查（2026-11-19）

新增 tests/motion_app_demo.c，在 CLion 重新加载 CMake 后选择 motion_app_demo。覆盖正常初始化、失败不改旧对象、空指针、普通/故障停止、保留目标/配置与重复停止，共 27 项通过。八个 C demo 合计 141 项通过；27 是断言数，不是 27 个独立运动工况。原用户应用代码保持。

下一步由用户实现设置目标、启动和周期执行；启动健康条件、异常锁定及故障恢复仍需逐步验收。本轮没有重跑模型场景，历史模型结果见之前报告。

## 2026-11-20：目标设置、启动与周期执行验证

用户完成 set_target/start/step：目标可在线修改，启动检查通信及有限反馈，运行中按原因进入故障并在本次调用清积分、置零电压；后续健康输入不能自动解除故障。motion_app_demo 已合入原 27 项与新增 45 项检查，共 72 项通过；八个 C demo 共 186 项通过，构建无警告。核心逻辑由用户编写；助手按授权补齐三个故障出口的 stop 调用、移除重复电压清零，并增加测试与记录。

CLion 继续选择 motion_app_demo 运行，无需新增目标。通信健康由布尔量注入，尚无真实报文计时；显式清故障接口、应用与动态模型联动、UART/CAN、FreeRTOS 和板上运行仍待完成。本轮没有重跑 Python 模型，不能据此推导运动性能。[测试记录](docs/test_report.md#2026-11-20目标设置启动与周期执行验证)。

## 2026-11-20：显式清故障验收与应用注释

用户完成 motion_app_clear_fault。清除前检查状态、通信、有限反馈与目标，再用当前配置初始化临时控制器并试算一拍；失败保留原对象，成功清故障回到停止，必须重新 START 才运行。临时积分和电压不会发布到真实应用。

motion_app_demo 新增 36 项恢复检查，合计 108 项通过；八个 C demo 共 222 项通过，构建无警告。motion_app.c/.h 已补接口与关键分支注释，去掉注释和空白后的内容一致，控制行为未改。CLion 继续运行原 motion_app_demo 目标。[本轮测试报告](docs/test_report.md#2026-11-20显式清故障验收与应用注释)。

下一步将完整应用状态机接入 PC 动态模型，验证启停、故障、清除及重新启动的时间序列；之后推进 UART/CAN 软件协议和 STM32/FreeRTOS。此次验收仅为主机 C 函数行为，未重跑 Python 模型，也未验证实际通信计时或板上运行。

## 2026-11-20：首个应用动态 demo

新增 sim/motion_app_demo.py，按七个学习部分注释：配置、C/Python 桥接、事件命令、时间调度、自动验收、结果输出和程序入口。复用用户 C 应用及既有 DCMotor，不重写控制算法。固定场景为 0.5 s 设目标 1 rad 并启动、1 s 停止、2 s 再启动，运行到 15 s；模型步长 1 ms、控制周期 10 ms。

在 CLion 终端运行：

~~~powershell
Set-Location 'D:\develop\FreeRTOS\PID_Motor_ContolSystem'
.\.venv\Scripts\python.exe .\sim\motion_app_demo.py
~~~

输出到独立的新目录，包含 trace.csv、trace.png 和 summary.json。阅读顺序建议 main → simulate → apply_event → load_app → assess → write_artifacts；先看整体调用，再看桥接细节。CMake 新增 motion_app_host 动态库，原 speed_p_controller 名称及旧脚本默认行为保留。

正常启停场景通过；新 demo 8 项检查、模型 6 项、原位置脚本 17 项及原 C 222 项均通过。1 s 停止时模型速度约 0.300504 rad/s，1–2 s 停止期间位置继续变化约 0.111353 rad，输出电压和积分均为零。这是教学模型数据，不能等同于真实马达或具体驱动刹车模式。

本阶段只做正常启停，通信始终健康；下一步才扩展动态故障、清除及重新启动。[验收记录](docs/test_report.md#2026-11-20首个应用动态-demo)。

本次演示输出：[曲线](output/motion_app_demo/20261120_start_stop_restart_ea1030f4/trace.png) · [原始数据](output/motion_app_demo/20261120_start_stop_restart_ea1030f4/trace.csv) · [报告](output/motion_app_demo/20261120_start_stop_restart_ea1030f4/summary.json)。

## 2026-11-22：通信故障锁存与显式恢复仿真

复用现有 C 应用，增加一个动态故障场景，控制代码和既有正常启停脚本保持。运行：

~~~powershell
.\.venv\Scripts\python.exe .\sim\motion_app_fault_demo.py
~~~

时间线：0.5 s 启动到 1 rad；1 s 注入通信不健康；1.5 s 清故障被拒；2 s 通信恢复但仍为 FAULT；2.5 s 直接启动被拒；3 s 清故障回到 STOPPED；4 s 新 START 后继续到达原目标。红色区域是故障锁存，灰色区域是清故障后等待启动。

本次 17001 行、1701 次周期调用。异常当拍输出/积分归零；1–4 s 输出始终为零，但模型继续移动约 0.113576 rad。新场景 7 项和旧启停 8 项 Python 检查、C 应用 108 项断言均通过。此处通信仅为健康布尔注入，没有 UART/CAN 报文计时，也没有板上验收。

[事件放大图](output/motion_app_fault/20261122_comm_fault_dfd0ca8e/events_zoom.png) · [完整曲线](output/motion_app_fault/20261122_comm_fault_dfd0ca8e/trace.png) · [原始数据](output/motion_app_fault/20261122_comm_fault_dfd0ca8e/trace.csv) · [仿真报告](output/motion_app_fault/20261122_comm_fault_dfd0ca8e/summary.json) · [本阶段验收](docs/test_report.md#2026-11-22通信故障锁存与显式恢复仿真)

本轮先学习曲线和应用行为，Python 桥接/调度实现暂不作为学习要求。下一步补非法反馈动态场景，再进入 UART 帧和超时计时。

## 2026-11-22：单拍非法反馈的动态验证

继续聚焦结果曲线，复用既有故障 demo 增加一个固定的反馈案例：

~~~powershell
.\.venv\Scripts\python.exe .\sim\motion_app_fault_demo.py --case feedback
~~~

通信始终正常；0.5 s 设目标 1 rad 并启动；仅 1.00 s 的控制采样送入 NaN 位置，1.01 s 恢复正常反馈；1.5 s 直接启动被拒；2 s 清故障回到停止；3 s 新 START 后继续跟踪；16 s 结束。真实模型位置、速度和电流始终有限，坏测量不等于模型状态被清零或污染。

共 16001 行、1601 次 step，仅 1 次 C step 收到 NaN；故障原因是 FEEDBACK_INVALID，异常当拍积分和电压归零。新反馈检查 8 项、旧通信 7 项、正常启停 8 项及 C 应用 108 项断言均通过。默认不带 --case 的通信场景保持，17001 行数据、事件和指标与上一组逐项相同。

[事件放大图](output/motion_app_feedback/20261122_one_nan_42003be5/events_zoom.png) · [完整曲线](output/motion_app_feedback/20261122_one_nan_42003be5/trace.png) · [CSV](output/motion_app_feedback/20261122_one_nan_42003be5/trace.csv) · [JSON](output/motion_app_feedback/20261122_one_nan_42003be5/summary.json) · [验收](docs/test_report.md#2026-11-22单拍非法反馈的动态验证)

下一步进入 UART 软件协议：先定义命令、帧格式与接收后的校验，再实现解析和有效通信超时计时。本轮没有接入真实传感器或板卡。

## 2026-11-22：UART 阶段启动，完整帧解码练习

下一阶段按“完整帧 -> 流式分帧 -> 命令与应答/状态 -> 有效通信超时 -> 板上 UART”的顺序推进。已有控制与应用保持；当前仅开始第一小节，不表示 UART 已完成。

新增 src/uart_protocol.c/.h、tests/uart_protocol_demo.c 和独立 CMake 目标 uart_protocol_demo。助手提供 CRC 辅助、帧规则和测试；用户只需实现 uart_protocol_decode_frame。详细字段、例子与六步指引见 [UART 第一节](docs/uart_protocol.md)。

CLion 重新加载 CMake 后，选择 uart_protocol_demo。当前应先出现 5 项 CRC PASS，再提示 PENDING、退出码 2，因为完整帧解码尚未实现；这不是全部通过。完成后准备的入口共有 32 项断言，当前 27 项解码检查尚未执行。

帧采用 AA 55、版本、载荷长度、序号、命令、最多 32 字节载荷和 2 字节 CRC；总长 8–40 字节。协议处理不调用 PI，不在接收中断里执行命令。首版含长度、校验、应答和 CAN 软件映射的范围保持。

## 2026-11-23：完整帧解码验收，进入逐字节接收练习

用户已修正 CRC 端序和版本检查；助手按新偏好直接移动局部变量声明，补充指针/长度保护、CRC 范围、低字节在前和成功后提交的注释。现有解码内容除声明移动、注释和空白外保持。完整帧 uart_protocol_demo 的 32 项检查已全部通过，无编译警告；C 应用 108 项回归通过。

下一节接口仍放在 uart_protocol.c/.h：UartStreamParser 持有缓存与 used，复位辅助已提供，用户只填写 uart_protocol_stream_feed。CLion 选择新目标 uart_stream_demo；当前仅复位检查 1 项通过，随后 PENDING/退出 2。用户完成后，准备的完整入口应有 16 项通过。

[完整帧规则与结果](docs/uart_protocol.md) · [下一节逐字节练习](docs/uart_stream.md) · [验收报告](docs/test_report.md#2026-11-23完整帧验收与逐字节练习准备)。实际 UART、命令与应答、接收超时和完整重同步仍待后续，首版边界保持。


## 2026-11-23：逐字节分帧验收，进入命令长度检查

用户完成 stream_feed 的帧头匹配、版本/长度提前检查、N+8 收齐判断与坏候选复位。原 16 项全部通过；将先前 5 项定位检查加入回归后，uart_stream_demo 共 21 项通过，uart_protocol_demo 仍 32 项通过，相关构建无警告。既有解析逻辑保持，仅补注释和回归测试。

下一练习只实现 uart_protocol_command_length_valid，位于 src/uart_protocol.c，声明位于同名头文件。CLion 重载 CMake 后选择 uart_command_demo：当前占位体运行应显示 PENDING、退出 2；准备的 18 项尚未执行，不算通过。规则为 START/STOP/CLEAR_FAULT/HEARTBEAT/GET_STATUS 无载荷，SET_POSITION 恰好 4 字节，未知命令与空指针拒绝，输入保持。

本轮没有执行运动命令、刷新通信时刻、解码位置整数或接入实际 UART。流解析验收范围不含半帧超时和从错误长度内部回扫恢复，V1-U01 尚未完成。[分帧记录](docs/uart_stream.md) · [命令练习](docs/uart_protocol.md) · [原始证据](docs/evidence/uart_stream_acceptance_20261123.json)。

## 2026-11-23：命令编号与载荷长度验收

命令编号与精确载荷长度已由用户完成：uart_command_demo 18 项通过；分帧 21 项、完整帧 32 项回归通过，合计 71 项主机协议检查，编译无警告。助手只整理空格、删除 switch/default 后不可达的冗余 return 并更新注释；判断逻辑保持。 CLion 的 uart_command_demo 现在应正常退出 0。下一步解包 SET_POSITION 的四字节小端有符号 mrad 并转换 rad，在实现前固定范围约束；命令执行、应答、有效通信超时和板上 UART 仍待后续。[证据](docs/evidence/uart_command_acceptance_20261123.json)。


## 2026-11-23：位置载荷解码练习准备

已有完整帧 32、分帧 21、命令长度 18 项回归通过。当前在 src/uart_protocol.c 填写 uart_protocol_decode_position，声明和契约位于同名头文件。CLion 重载 CMake，选择 uart_position_demo；当前 PENDING/退出 2，25 项尚未执行，不记为通过。

四字节载荷按小端二进制补码表示有符号 mrad；调用方传正整数 max_abs_position_mrad，先在整数域检查包含端点的对称范围，再转换 float rad。常规测试上限为 10000 mrad（±10 rad），只是测试配置，不是最终硬件行程。失败保持输入和旧输出。输入必须为 SET_POSITION/4 字节，本函数不执行应用或刷新通信时间。

[练习契约与步骤](docs/uart_protocol.md) · [准备证据](docs/evidence/uart_position_scaffold_20261123.json)。


## 2026-11-23：位置参数解码验收，进入完整命令分发练习

用户完成位置解码，uart_position_demo 25 项通过，既有完整帧 32、分帧 21、命令长度 18 项保持通过，共 96 项主机协议检查；构建无警告。 小端字节显式拼接，以 int64_t 还原 32 位补码，在整数域判断对称范围，最后转换 float rad 并提交输出。助手仅修正空格和完成注释，既有实现去注释/空白后保持。

下一练习一次实现 uart_command.c 中的 uart_command_execute，接口见 uart_command.h；六条命令分别复用现有 MotionApp API。CMake 新目标 uart_dispatch_demo 已准备 30 项，当前 PENDING/退出 2，尚未执行，不记 PASS。输入快照和非法请求检查已代写，业务 switch 由用户完成。[完整练习](docs/uart_commands.md) · [位置验收与下一练习证据](docs/evidence/uart_position_acceptance_20261123.json)。

尚未编码应答/状态、刷新通信时刻或接入真实 UART；GET_STATUS 在本练习只接受请求，不代表已经发送状态。communication_ok 仍由测试注入。

## 2026-11-24：六命令分发验收，进入 ACK 完整练习

用户完成六命令分发，助手按本轮明确授权修正 SET_POSITION：先解包到局部 float，再由 motion_app_set_target 判断是否保存，避免故障拒绝仍改变目标。修正后的故障测试使用不同的新旧目标，分发 30、既有协议 96、MotionApp 108 项主机断言全部通过，共 234 项，相关构建无警告。此次验收仅限主机分发层，首版尚未整体验收。

下一完整练习是普通帧编码和 ACK 构造。已准备 uart_protocol_encode_frame、uart_command_build_ack、头文件契约及 uart_ack_demo 32 项；当前核心为占位，PENDING/退出 2，0 项执行。一次完成两个函数后统一检查。ACK 编号 0x80、2 字节载荷“原命令/结果码”、序号回显；C 枚举与线上码显式映射。详见 [完整练习](docs/uart_ack.md) · [本轮证据](docs/evidence/uart_dispatch_acceptance_20261124.json)。

本轮不验证真实 UART/FreeRTOS 或电机。状态快照/GET_STATUS、有效通信计时、完整重同步、CAN 映射和板上验收仍待后续。

## 2026-11-24：ACK/帧编码验收，准备完整状态快照练习

用户完成 ACK 显式结果映射与局部提交，uart_ack_demo 32 项通过；分发 30、完整帧 32、分帧 21、命令长度 18、位置解码 25、MotionApp 108 均保持通过，共 266 项 C 断言，无编译警告。 助手只清理已完成 TODO/注释，编码及 ACK 核心 token 保持。

下一练习一次维护 init/start/step/stop/clear_fault 的快照语义并实现 motion_app_get_status；所需类型、缓存字段、getter 占位、36 项测试和 CMake 目标已准备，当前 PENDING/退出 2，0 项执行。MotionApp 新增缓存同步到 Python ctypes，C/Python 布局核对通过，原 8 项启停仿真检查通过；快照业务尚未实现。

[完整练习与输入输出/连接](docs/motion_status.md) · [ACK 验收证据](docs/evidence/uart_ack_acceptance_20261124.json)。状态帧、实际通信超时、STM32 UART 和物理 CAN 尚未验收。

## 2026-11-24：状态快照保存与只读查询验收

按用户明确授权补齐应用生命周期中的快照维护和只读 getter，并修正用户采样分支的提前返回。状态快照36项、旧C回归266项全部通过，共302项；Python启停8、通信故障7、反馈异常8项全部通过，共23项，相关CMake构建无警告。

start/clear_fault仅成功后采纳反馈；stop及停止/故障step分支清请求/实际电压和积分，保留反馈；init沿用局部零初始化，set_target保持缓存。step对非法反馈只标无效并保留上一组有限值，随后继续状态机，避免跳过故障停机。getter复制独立MotionStatus，不再运行PI。生命周期/getter由助手按本轮授权实现，用户已写的正常反馈/控制结果保存保留。

[本节契约与当前状态](docs/motion_status.md) · [验收证据](docs/evidence/motion_status_acceptance_20261124.json)。下一完整功能为GET_STATUS状态帧：读取该快照后编码，复用既有帧编码层；当前查询命令仍只有OK ACK，尚未发送状态内容。通信超时和板上UART仍待后续。

## 2026-11-24：下一完整练习 GET_STATUS 状态报文

已准备GET_STATUS状态帧和统一请求入口两个占位函数、重复入口/字段检查、40项测试及CMake目标；新uart_status_demo为PENDING/退出2，0项执行。旧302项C检查通过，无编译警告；19条Python独立黄金向量经既有C解码器核对通过。 状态命令0x81、23字节载荷，包含state/fault/flags及五个binary32小端数值，总帧长31。合法查询只生成STATUS，其余处理结果生成ACK；响应编号不再被应答。

本轮用户一次实现uart_command_build_status与uart_command_process_request，普通帧编码、getter和状态机继续复用。[完整输入输出、调用关系与步骤](docs/uart_status.md) · [准备证据](docs/evidence/uart_status_scaffold_20261124.json)。当前状态回传仍未实现，不能将占位/固定向量核对计为新功能验收；本轮未重跑Python动态模型或板上测试。

## 2026-11-24：GET_STATUS完整链路验收，进入有效通信计时

用户完成两个核心函数。uart_status_demo完整40项、既有8个入口302项全部通过，共342项C检查，构建无警告。统一入口仅执行一次命令：合法查询读已有快照生成STATUS，其余结果生成ACK；两个成功出口均正确。助手只整理完成注释和空格，没有改变业务token。本轮未重跑Python动态模型。

下一完整练习在src/comm_watchdog.c填写init/mark_valid/is_healthy，参数保护、26项测试和CMake目标comm_watchdog_demo已准备，当前PENDING/退出2、0项执行。由纯uint32毫秒差值生成communication_ok，先在主机测试连接MotionApp；未接真实UART或FreeRTOS时钟。[完整练习](docs/comm_watchdog.md) · [本轮验收证据](docs/evidence/uart_status_acceptance_20261124.json)。

## 2026-11-24：通信看门狗验收，进入完整UART服务练习

用户完成三个通信计时函数。comm_watchdog_demo26项、原有342项回归全部通过，共368项C检查，构建无警告。助手只把完成的TODO改成说明注释，业务token保持。验证覆盖首消息、精确边界、回绕、重新保活及故障显式恢复；本轮未重跑Python动态模型。

下一完整练习是uart_service.c两个函数，将分帧、命令处理、应答编码和有效通信保活连接为一个逐字节入口。接口/重复参数保护/24项测试及CMake已准备，当前PENDING/退出2、0项执行。[流程与数据结构、完整步骤](docs/uart_service.md) · [本轮证据](docs/evidence/comm_watchdog_acceptance_20261124.json)。控制周期仍由调用方独立触发；未接实际UART或STM32时钟。

## 2026-11-24：逐字节UART服务主机验收

用户完成init及分帧/请求处理主流程；助手按明确授权补齐编码失败检查、STATUS或OK/REJECTED ACK保活、真实长度提交及READY返回，并去掉将本次反馈覆盖成旧app缓存的赋值。uart_service_demo原24项及新增3项共27项通过，旧368项回归通过，共395项C检查，构建无警告。

每次调用只投递一个字节；parser跨调用保存候选，只有收齐有效请求的那次才执行命令。随后encode编码的是reply应答，不是再次执行输入命令。新增检查覆盖当前反馈来源、NaN反馈不能被旧缓存掩盖，以及START前七字节不执行/最后字节仅处理一次。查询不运行PI；本轮未重跑Python模型。

[调用流程与当前状态](docs/uart_service.md) · [原始验收证据](docs/evidence/uart_service_acceptance_20261124.json)。下一完整练习为半帧超时与接收恢复，尚未实现；真实UART、板上时钟与FreeRTOS时序仍未验证。

## 2026-11-24：进入STM32实物工程配置

不再将半帧超时作为上板前置练习，接下来直接生成firmware/stm32独立CubeMX/CMake工程。已核对ARM GCC13.3.1、CMake4.3.1、Ninja1.13.2与本机F1固件包1.8.7。七个已有C模块通过Cortex-M3单独交叉编译，无警告；尚未链接完整固件或上板。

本轮一次配置HSE8MHz/72MHz、SWD、HAL TIM4、USART2 PA2/PA3、RX循环DMA6/TX普通DMA7、CMSIS-RTOS2与两个业务任务。ControlTask独占app/service/模型，UartTxTask负责发送；不在通信任务重复修改app。用户生成CubeMX骨架后，助手处理构建引用和后续实物适配。[具体清单](docs/stm32_bringup.md) · [ARM编译记录](docs/evidence/arm_core_compile_20261124.json)。
