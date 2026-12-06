# 当前架构与验证边界

## 2026-12-06：V1.0 完整验证闭环（双自动化入口封板）

- 顶层验证入口由 `tools/run_pc_regression.py`（PC 32 项全量回归 + ARM 编译/语法门禁）与 `tools/stm32_board_tool.py`（实板烧录、UART 验收、OpenOCD+GDB 符号采集）组成，叠加 `simulink/` 的 MIL/Stateflow 仿真，形成完整的 V1.0 开发与回归体系。

## 2026-12-06：Simulink + Stateflow 联合 MIL 仿真完备

- `simulink/` 新增 `dc_motor_stateflow.slx` 与 `stateflow_scenario.m`，在 MIL 层补齐了与手写 `src/motion_app.c` 等价的图形化三态安全状态机（`STOPPED / RUNNING / FAULT`），通过 `enable_ctrl`（电压乘零）与 `reset_int`（积分器电平复位）耦合至双环控制器。

## 2026-12-05：补充 Simulink MIL 仿真与三方对标验证链

- 新增独立的 `simulink/` 目录（`motor_params.m`、`dc_motor_open_loop.slx`、`dc_motor_closed_loop_mil.slx`、`compare_mil_sil_board.m`），与现有 C 核心、Python 模型和 STM32 固件共享同一组电机与控制器参数。
- 形成三层一致性验证闭环：**Simulink MIL（`double` 连续对象 + 10 ms 离散后向欧拉控制器）↔ PC 手写 C SIL（最大位置差 `0.022 mrad`）↔ STM32 实板 FreeRTOS + 串口实测**。

## 2026-12-04：CAN 命令分发接入与双协议共享控制核心

- 新增 `src/can_command.h/.c`（及 `tests/can_command_demo.c`），形成与 `uart_command` 对称的无硬件依赖命令处理层：`can_command_process_frame()` 在解码成功后驱动共享的 `MotionApp`，输出 1 帧 `ACK` 或 2 帧 `STATUS_1`/`STATUS_2`；对非法/他节点帧保持零副作用静默拒绝。
- 至此，项目形成“核心控制算法（`speed_controller` / `position_controller`）→ 应用状态机（`motion_app`）→ 双传输协议封装（`uart_*` 实板验证 / `can_*` 离线同语义验证）→ STM32 FreeRTOS 板上模型与自动化验收工具”的完整 V1.0 架构。

## 2026-12-04：CAN 软件协议编解码层落地（与硬件/HAL 解耦）

- 新增纯 C11 模块 `src/can_protocol.h/.c`（及主机测试 `tests/can_protocol_demo.c`），复用了 `MotionState`/`MotionFault`/`MotionStatus` 语义，无任何 HAL/RTOS/bxCAN 寄存器依赖，已通过 PC（21/21 PASS）与 ARM Cortex-M3 交叉编译检查（0 警告）。
- 协议层采用方案 B（1 字节位掩码 + `STATUS_1`/`STATUS_2` 双帧 + 优先级排序标准 ID）；下一步在其上接入 `MotionApp` 命令分发并与 `uart_command` 做离线同语义对照。

## 2026-12-03：运行态并发验收、任务栈/堆观测与工具链入口

- **板载观测路径**：`freertos.c` 新增 `SystemResourceStats`（`system_resources`），在 `end_cycles` 之外每 50 轮（500 ms）及 `control_timing.ready` 冻结当拍采集 `heap_4` 剩余/历史最小余量与 `ControlTask`/`UartTxTask` 栈高水位。65 s 运行态+通信并发实测取得 `update_count=156`、`ControlTask` 栈峰值 `732/2048 B`、`UartTxTask` 栈峰值 `240/1024 B`、堆已用 `4208/8192 B`、`tx_failure_count=0`，同时 `control_timing` 采满 6000 轮（`RUNNING=5257`）且 `overrun=0`。
- **PC 自动化验收入口**：新增 `tools/stm32_board_tool.py`（`ports`/`build`/`flash`/`inspect`/`status`/`accept`），通过 OpenOCD + `arm-none-eabi-gdb --batch`（先 `monitor halt` 再读符号）与 Windows 串口完成闭环、超时恢复及运行态计时自动化验收；后续 CAN 软件协议模块（`src/can_protocol.c/.h`）保持与硬件/HAL 解耦。

## 2026-12-01：DWT 停止态基线实测

首次板上计时读取到 ready=true，6000 个单轮样本、5999 个周期；状态分布 STOPPED6000/RUNNING0/FAULT0。结果确认当前停止态任务调度与软件模型推进路径具有实际计时记录，未覆盖运行态 PI/通信压力。统计冻结后通过调试器读取，未扩展 UART 协议。

## 2026-12-01：控制任务 DWT 计时实现（待板上读取）

计时保留在 freertos.c USER CODE 区，不新建任务/队列/中断。ControlTask 开始处 A、通信/控制/模型结束处 B 读取 DWT->CYCCNT；A-A 为周期，B-A 为单轮处理经过时间，包含中断/抢占，不包括后续统计和 vTaskDelayUntil 等待。统计按 6000 轮冻结，首轮不计周期，完整窗为 5999 个周期；只有 ControlTask 写，volatile 供调试观察，暂停后读或读取冻结结果，不提供跨任务一致快照。

## 2026-12-01：正向定位与手动串口阶段收尾

现有数据链已获得实板记录支持：UART 请求→应用状态机→位置 P/速度 PI→板上软件电机模型→STATUS 应答。控制性能来源是软件模型；串口采样不能证明控制周期。结束重复手动发帧，下一阶段在固件内部测控制周期和执行时间。

## 2026-12-01：负向定位过程记录

本轮实板软件模型按负向目标工作，5条STATUS均RUNNING/NONE/反馈有效，请求与输出电压一致。状态点由PC串口约每秒查询获得，第一点距START约2.019s，不能替代10ms内部控制轨迹或确认起动初态。

## 2026-11-30：有效状态采集与+1rad保持曲线

本次板上记录成功覆盖控制运行同时周期查询：21条GET_STATUS对应21条STATUS，采样状态均RUNNING/NONE/反馈有效。状态查询间隔来自PC日志，中位约1.003s，不是FreeRTOS控制周期。当前数据仅反映+1rad目标附近保持，不能据此得出位置阶跃稳定时间。

## 2026-11-30：反向实验日志诊断

本次日志再次区分命令ACK与反馈STATUS：设位置反复成功只说明目标被保存，既不启动运动，也不返回位置/速度。自动发送必须重复GET_STATUS以获得快照；位置和启停命令单次发送。首次设位置到START相隔约41.8s，超过5s保活配置；ACK不能证明当时的应用状态。

## 2026-11-30：慢速串口协议与闭环实操

实际UI联调发现当前串口工具自动发送期间会禁用单次发送按钮；教学时暂停查询、单次命令、恢复查询。为给UI操作留时间，当前查询1000ms、watchdog5000ms；超时仍锁存FAULT，恢复查询不自动解锁，CLEAR后需START。STATUS被分7+24字节显示，合并后31字节CRC有效，验证字节流边界与协议帧边界不同。

## 2026-11-30：板上闭环接入审查通过

当前ControlTask顺序为：检查旧保活是否超时，必要时先锁存故障；模型反馈写入context；处理最多128字节请求并应答入队；重新读取时间和保活状态；执行应用step；以实际输出电压推进模型10ms；周期延时。前置step仅在RUNNING且通信不健康时进入故障路径，不更新PI；每轮至多一次正常PI计算。停止和故障状态仍推进模型。

## 2026-11-30：查询链复盘与板上模型准备

新增无HAL/RTOS依赖的MotorModel模块，保存电流A、速度rad/s、位置rad。motor_model_step(model, voltage_v, load_torque_nm)固定推进10ms，十个1ms显式Euler子步，同步读取旧状态导数、有限值检查并原子提交。ControlTask将独占模型；当前尚未接入。计划顺序：先处理既有通信超时→采纳模型反馈→解析命令→正常控制step→推进模型→周期延时。

## 2026-11-30：首次真实UART查询成功

已获得第一条真实查询往返证据：PC HEX请求→板上协议处理→31字节STATUS返回。状态为STOPPED、fault NONE、反馈无效，符合尚未接入模型的设计。此证据支持整条收发路径至少一次工作，不证明控制实时性、通信压力或故障恢复已验收。

截图见[首次实板应答](evidence/uart_get_status_board_20261130.png)。

## 2026-11-30：ControlTask接通与ARM构建

收发任务已在代码中连接：ControlTask持有MotionApp和UartService，每轮最多消费128字节，完整应答按值入队；UartTxTask独占TX发送。10ms目标释放使用vTaskDelayUntil，实际抖动未测。当前反馈为NAN，仅查询链路，尚无模型推进或运动控制运行。

## 2026-11-29：TX队列与发送任务审查

TX路径已接入深度4的UartTxFrame队列及唯一发送者UartTxTask；整帧按值复制，任务局部frame在uart_transport_send返回前保持有效。队列、任务创建失败进入Error_Handler。ControlTask尚未接入，不具备完整收发链。

更新日期：2026-11-19。

## 当前运行方式

控制算法是 Windows 主机上的 C11 模块。速度闭环已有 Python + ctypes 常驻入口；位置 P 与速度抗饱和 PI 已组合为 C 位置控制器，有历史离线模型实验记录和当前单拍集成检查。STM32、FreeRTOS、UART 和 CAN 尚未在本项目接入。

教学模型以 1 ms 步长推进，已有闭环实验以 10 ms 控制周期调用 C 算法并保持输出。这些时间属于模拟时间；本机函数测试中的 dt 参数不证明 Windows 或 STM32 的实时调度性能。

## 位置与速度控制链

```text
目标位置 rad ─┐
反馈位置 rad ─┴─> 位置 P ─> 原始速度指令 rad/s
                                  │
                               速度限幅
                                  │
                       限幅后速度参考 rad/s
                                  │
反馈速度 rad/s ────────────────────┴─> 速度抗饱和 PI
                                            │
                                      请求电压 V
                                            │
                                         电压限幅
                                            │
                                      实际电压 V
                                            │
                                      教学电机模型
```

| 模块 | 职责 | 当前验证 |
| --- | --- | --- |
| speed_controller.c/.h | 速度 P/I/PI、条件积分抗饱和、速度参考及实际电压限幅，保存 SpeedI 类型 | 原七个 demo、速度模型与位置场景回归 |
| position_controller.c/.h | 位置 P 与速度内环组合；配置、积分副本、结果检查和快照 | 位置 demo 70 项、位置脚本 17 项通过 |
| motion_app.c/.h | 应用层目标、启停、周期执行、故障锁定和显式恢复 | C 检查 108 项及正常启停动态 demo 通过；动态故障与板上待完成 |
| tests/*_demo.c | 八个入口，案例/断言与实现分离 | 当前 222 项通过，含应用 108 项 |
| sim/motor_model.py | 教学电机方程、RK4、速度和累计角度反馈 | 本轮 6 项模型自检通过 |

位置使用带符号累计角度；当前没有圆周最短路径、位置外环积分、轨迹规划或加速度闭环。

## 状态与输出快照

- `PositionControllerConfig` 保存增益、速度上限、电压上限和 dt。当前字段名 `speeed_limit_rad_s` 沿用源码拼写。
- `PositionController.speed_integrator` 是跨调用保存的状态，其 `integral_v` 表示已经乘 Ki 的累计积分电压。
- `PositionControllerOutput result = {0}` 是本拍局部快照。填完位置误差、速度指令、P/I、电压和标志后，用一次 `*output = result` 发布。
- 每拍只调用一次有状态的 `speed_pi_aw_update()`。额外读取 P 或积分用于日志时，不再执行积分更新。
- 抗饱和返回的是未限幅请求；之后仍需独立调用电压限幅。候选总请求、真实 I、最终请求和实际电压分别记录。
- `position_controller_reset()` 当前只清除积分并保留配置；此前已保存的输出对象不会自动随 reset 改变。

当前由单线程顺序调用，尚未引入任务、锁、队列或中断共享状态。RTOS 阶段再明确控制状态的唯一写入者和快照传递方式。

## 表驱动单拍验证

`tests/position_controller_demo.c` 用 `UpdateCase cases[]` 保存输入和手算预期值，循环共用检查函数。当前三条数据分别覆盖正常正向计算、速度指令正向超限，以及电压饱和时拒绝加深饱和的候选积分。

归档的三条单拍版本每条初始化并调用一次 update，共 37 项。入口后来加入连续调用，后续版本需重新回归，不能继承历史 PASS。多拍在序列外初始化，以少量精确案例和自动性质/场景验证，不逐拍手填预期。

## 模型实验与后续工作

历史位置模型实验已运行，汇总和三张图归档于 `docs/evidence/position_stage_20261117/`，指标和适用条件见测试报告。该历史实验来自临时辅助脚本，尚未整理为项目内常驻位置仿真入口；CSV 原文件仍在原归档目录。

正向电压饱和案例已有归档证据；下一步收尾少量跨拍/reset/快照/异常检查，整理常驻位置模型与自动指标，再推进状态机、通信和 STM32/RTOS。init/update 的入口与可见结果校验已于 2026-11-19 完成本机检查；应用层仍需消费失败返回值、进入故障并停止输出。

参见 [设计决策](design_decisions.md)、[测试报告](test_report.md)、[硬件说明](hardware.md)。

## 首版目标架构（已确认，待实现/整体验收）

范围依据为 [首版范围与验收约定](project_scope.md)。

- PC：同一 C 控制模块 + Python 模型，固定逻辑步长闭环，自动运行场景和判定。
- STM32：C 控制 + 轻量模型 + FreeRTOS 周期执行，独立产生反馈；UART 传命令与状态。
- 应用：停止/运行/故障；通信超时或非法反馈触发故障，清除后停止，需再次启动。
- 协议：UART/CAN 共用命令语义、各自封装；UART 实际通信，CAN 仅软件编解码。
- 验证：精确案例、自动性质/状态机/协议、常驻动态场景、板上时序与资源测量。

控制状态由控制执行路径持有，通信提交命令并读取快照。任务/中断、队列或邮箱、时基与日志节流在实现前按数据流制定。板上模型与 PC RK4 模型分别声明参数和离散方法，不要求曲线逐点一致。

真实电机、物理 CAN、标准工业协议栈、速度模式、轨迹规划、实时界面和全自动烧录后置。全部已选首版范围保留，允许超过 20–30 小时目标投入。

## 2026-11-19：常驻位置仿真与自动检查

新增 sim/closed_loop_position.py，以 ctypes 镜像当前 C 配置、控制器状态和输出结构，复用已有共享库构建/加载、SpeedI 和 DCMotor。没有修改 C API、算法、CMake 或旧仿真入口。

每次仿真只创建并初始化一次 C 控制器与模型。整数步号安排 1 ms 模型推进和 10 ms 控制调用；每个控制时刻只调用一次 position_controller_update，取 voltage_applied_v 作用于模型，在下一拍前保持输出。CSV 的 tracking_error_rad 使用当前模型状态；C 输出字段（包括 position_error_rad）是控制快照，在控制时刻之间保持。

场景表描述目标、负载、时长及电压能力；覆盖正负定位、反向、两种电压能力和负载变化。判定层检查时间网格、实际 C 调用次数、输出保持、有限值、限幅、P+I/标志与联合稳定带，不逐拍手填答案。每个事件分段计算稳定时间，必须在该段末尾至少持续 1 s 满足位置/速度双条件。

sim/check_closed_loop_position.py 当前有 17 项检查，覆盖真实 C 调用、状态/快照/reset、序列与输入边界、零执行器能力及故意损坏记录的失败检测。新增三项直接调用原生 C init，绕过 Python 前置验证，检查非法配置/空指针被拒绝、失败保留状态及合法初始化清零。update 的失败保留状态已完成本机检查；应用状态机、通信与板上部分仍待实现。

### 初始化入口契约（2026-11-19）

init 依次执行指针检查、六个字段的 isfinite 检查、数值范围检查。dt_s 必须为正，其余五个字段非负，零增益/零限幅合法；C 不要求周期对齐 Python 模型的时间网格。全部通过后才复制配置并清零积分。任一检查失败返回 false，不写入控制器，调用方不得在首次初始化失败后继续 update。

demo 只构造配置、调用模块并检查返回值；校验实现不放在 demo 内，否则 DLL、后续 STM32 调用方会绕过保护。C API 不变，update 的计算与状态更新逻辑本轮未改。

### update 本拍试算与保存（2026-11-19）

前提：控制器成功初始化，配置经 init 设置，单个调用方顺序更新。检查指针、三个输入和旧积分的有限性后，用局部 next_integrator 调用一次抗饱和 PI，填充局部 result；八个浮点结果全部有限后才保存状态与输出，失败不写入。零/负输入合法。

保留旧输出不等于安全停机，后续应用状态机须处理 false 并把执行输出置零；本接口不提供跨任务原子性。检查范围为入口和八个可见浮点结果，不宣称检测底层算法中所有已丢弃的试算溢出。

## 2026-11-19：按控制职责聚合算法

依赖方向为 motion_app -> position_controller -> speed_controller；测试入口统一在 tests，公共头文件搜索路径由算法库向调用方传递。speed_controller 包含六个既有速度/限幅函数和 SpeedI，position_controller 包含位置 P 与 init/update/reset。十个函数的签名和函数体经去注释/空白对照一致，结构体成员顺序与现有字段拼写保留。

原 demo 目标和 speed_p_controller 动态库名称保留，CMake 只编译两份算法实现，七个 demo 链接该库；Python ABI 不变。仿真源码哈希清单增加 tests 路径。motion_app 原文件逐字保留，本轮只整理控制模块，没有推进新的状态机行为。历史证据中的旧源文件路径不改写，当前路径以本节和 README 为准。

## 应用基础接口的正式验证（2026-11-19）

motion_app_demo 使用真实应用实现与算法库验证 init/stop，27 项断言已通过。测试中直接赋状态只用于模拟运行/故障初态；生产状态转换继续通过待实现的命令和周期接口完成。应用代码不放入速度/位置算法模块，当前仍未引入任务、时间戳或串口依赖。

## 2026-11-20：目标设置、启动与周期执行验证

应用保留目标；set_target 只存有限目标，不清积分或立即重算。START 仅从停止且无故障、反馈有限及通信健康时进入运行，清积分且输出零；重复 START 或故障时 START 被拒绝。STEP 在停止/故障时保持零输出和零积分；运行时先检查通信、反馈，再调用一次控制器并发布电压。

通信异常、反馈非法、控制计算失败均先记录故障状态与原因，再调用 stop，实现同一次调用内清积分及输出。已有故障保持锁定。communication_ok 由外部注入，不包含时钟、串口驱动或实际超时机制；本模块仍为顺序调用的普通 C，不提供并发同步。清故障接口是下一步，完整恢复链尚未验收。

## 2026-11-20：显式清故障验收与应用注释

clear_fault 仅接受有原因的故障状态。所有可能失败的检查在写真实对象前完成：通信、目标/反馈有限性，以及当前配置下的临时控制试算。临时控制器通过 init 从零积分建立，试算输出只用于判断是否允许恢复，不复制回真实控制器或应用电压。

成功后 stop 清真实积分/电压，清原因并回到 STOPPED，目标与配置保留。正常 step 不会自动启动，新的 START 才允许运行。失败保留完整应用及原故障原因。六个应用接口、状态字段和关键分支已有中文注释；应用仍由单一执行路径顺序调用，未新增同步或 RTOS 机制。

## 2026-11-20：首个应用动态 demo

新增 motion_app_host 共享库，只编译应用层并链接既有 speed_p_controller 算法库；Python 用 ctypes 描述 MotionApp 并调用公开命令/step。原算法库和 C API 不变；既有 load_library 增加目标参数，默认仍构建/加载 speed_p_controller。

仿真循环每 1 ms 推进电机，每 10 ms 先处理本时刻事件，再执行一次应用 step，记录当前时刻状态，最后推进模型。输出在两个控制时刻之间保持。应用 STOPPED 时模型仍继续演化，场景不直接修改应用状态或模型运动状态。事件单独记录命令前后快照，区分 START 本身置零与随后的控制计算。

此次只实现正常启停、comm=true 的单一场景。动态故障场景以后需明确预期的 false 返回，不能沿用此健康场景将所有 false 视为失败。记录仅读已有状态，不重复计算积分。

## 2026-11-22：故障动态场景

新增 sim/motion_app_fault_demo.py，复用正常 demo 的 MotionApp ctypes 布局/加载器与既有模型，仅补 clear_fault 的函数绑定。Python 按事件表改变 communication_ok 或调用 C 公共命令，不直接写应用状态、故障原因或模型运动状态；C 实现故障锁存与恢复。

每 10 ms 调一次 step，FAULT 下返回 false 是预期处理结果；记录返回值并按预先固定的状态时间线验收，而非将所有 false 当成脚本失败。模型以 1 ms 步长继续演化；清故障的临时试算不发布真实输出。事件前后保留快照，拒绝命令还检查完整应用字节保持。

这是应用层故障响应仿真。通信健康状态不是通过 UART 帧、时间戳或看门狗产生；真实超时检测仍属于后续通信模块。现有 C API、算法和正常 demo 均保持。

## 2026-11-22：单拍非法反馈的动态验证

既有 motion_app_fault_demo.py 增加 --case feedback，默认仍为 communication。两个固定场景共用时间调度、模型推进、C 应用调用、数据输出和验收；原正常启停脚本、C API 与 CMake 保持。新反馈场景仅在一个控制采样将传入 C 的位置改成 NaN，速度仍为真实模型的有限反馈，communication_ok 始终为 true。

模型状态与报告给控制器的测量值分别记录：position_rad/speed_rad_s/current_a 是真实模型状态，feedback_position_rad/feedback_speed_rad_s 是采样后送入 C 的 float32 值，在两拍之间保持。feedback_valid 是仿真注入的有效标志，C 仍通过自身 isfinite 检查判断非法输入。

CSV 的空反馈位置、JSON 的 null 配合 feedback_valid=0 表示注入 NaN，不表示位置为零；直接检查 C 调用实参证明确实传入一次 NaN。真实模型状态、电压和积分必须有限，不能因测试允许坏反馈而放宽它们的检查。新 JSON schema_version=2，记录 case 与反馈注入说明；历史输出保持。

## 2026-11-22：UART 第一节的模块边界

新增 uart_protocol.c/.h，先处理完整帧校验/解码，独立 CMake demo 不链接算法或应用。现有 src 六个 C/头文件逐字保持。UART 原始字节未来经流式分帧、本节完整帧校验、后续命令/参数校验，才交控制执行路径调用 motion_app；解析器不更新 PI、状态或保活时刻。

当前已提供纯 CRC 辅助及解码占位，UartFrame 保存序号、命令、载荷长度和固定 32 字节载荷。仅全部校验通过才写输出，失败保留旧对象。CRC 正确不代表命令合法：未知编号由下一层拒绝，本节帧层原样保留。命令长度、参数、应答/状态编码、字节流重同步与超时均待后续。

状态上报需要区分请求/实际电压；现有 MotionApp 未保存请求电压快照，后续接入前补该数据路径。禁止为遥测额外运行一次有状态控制器，不能把实际电压当作请求电压。协议规则与练习见 uart_protocol.md。

## 2026-11-23：完整帧解码验收与字节流边界

uart_protocol_decode_frame 已通过 32 项。完整帧长度、帧头/版本、长度关系与 CRC 通过后才发布局部 UartFrame，未知命令仍由后续命令层处理。本轮仅修正用户局部变量声明顺序并增加注释；没有更改现有控制或应用算法。

新增 UartStreamParser（40 字节缓存和 used）及 stream_reset/stream_feed 接口，仍位于同一协议模块。reset 已提供，feed 是待用户实现的占位体；它将跨调用保留候选字节，只有合法完整帧才写输出并返回 true，false 时保持输出。它应复用现有完整帧解码，不计算 PI 或执行命令。

本轮流式练习采用明确的小范围恢复规则：帧头阶段支持 AA AA 55，坏版本/超长长度/坏 CRC 后丢弃当前候选，从后续新字节搜索。半帧接收超时和从错误长度吞入的字节中找回帧待后续增强，不能把本节脚手架视为完整 V1-U01。见 uart_stream.md。


## 2026-11-23：分帧状态机验收与下一层边界

已完成流式分帧：调用前 used=0/1/2/3 分别对应首帧头、第二帧头、版本和长度，每个字节只处理一次；used>=4 时长度字段已有效，统一接收序号、命令、载荷与 CRC。达到 N+8 后调用完整帧解码，校验成功或失败都结束候选；false 时保持旧输出。

原 16 项及新增 5 项共 21 项通过，完整帧 32 项保持。新增检查直接观测错误字节后 used 归零，补足仅检查最终帧可能漏检的状态路径。缓存填 A5 再 reset 后正常收帧，证明候选外旧字节不参与判断。

下一节 uart_protocol_command_length_valid 只识别支持的编号及精确载荷长度，输入是 UartFrame，不依赖 MotionApp、HAL 或 RTOS。它不解包位置、不验证位置范围、不执行命令、不刷新通信时间；参数解码、执行路由、应答及有效通信计时后续逐步完成。

## 2026-11-23：命令长度检查验收

命令编号与精确载荷长度已由用户完成：uart_command_demo 18 项通过；分帧 21 项、完整帧 32 项回归通过，合计 71 项主机协议检查，编译无警告。助手只整理空格、删除 switch/default 后不可达的冗余 return 并更新注释；判断逻辑保持。 本函数保持纯输入检查：五种无参数命令要求 N=0，SET_POSITION 要求 N=4，未知编号或 NULL 拒绝。它只证明编号/长度匹配，位置范围、业务状态、执行结果和有效保活分别在后续层处理。


## 2026-11-23：位置参数解码接口准备

新增 uart_protocol_decode_position(frame, max_abs_position_mrad, target_position_rad) 占位，与现有协议函数放在同一对文件中。复用命令长度规则，并要求编号为 SET_POSITION；只将其四字节小端补码载荷还原为整数 mrad、检查传入范围并转换 rad。输入只读，失败不写输出，成功最后提交。

本接口不接收串口字节、不复核 CRC、不调用 MotionApp，也不判定通信健康。新 uart_position_demo 独立链接协议模块，准备 25 项；当前 PENDING。既有 71 项协议回归保持通过，参数范围通过后还需后续执行层处理业务状态。


## 2026-11-23：位置解码完成与命令分发层准备

用户完成位置解码，uart_position_demo 25 项通过，既有完整帧 32、分帧 21、命令长度 18 项保持通过，共 96 项主机协议检查；构建无警告。 位置输入要求 SET_POSITION/4 字节，上限为调用方正整数 mrad。最大整数范围内 float 输出存在量化；验收不宣称全范围 1 mrad 输出分辨率。

新增 uart_command.c/.h 作为 UART 与应用的连接层，输入 MotionApp、已解出的 UartFrame 和只读 UartCommandContext（反馈位置/速度、communication_ok、位置上限）。该层复用协议校验/位置解码和应用接口，不运行周期 step。控制状态仍由同一执行路径持有，后续 RTOS 接收任务提交命令，不能把本函数当作接收中断入口。

C 层结果分 INVALID、OK、REJECTED，分开表达非法请求和应用拒绝。SET_POSITION 的数值非法为 INVALID；范围内目标在故障状态下被拒为 REJECTED。HEARTBEAT/GET_STATUS 只返回 OK 且不修改应用；应答、快照编码和有效通信计时仍在后续。新模块核心未实现，30 项测试 PENDING。

## 2026-11-24：命令分发主机验收与返回路径准备

六种请求统一由 uart_command_execute 路由到现有 MotionApp API。SET_POSITION 先解码到局部值，应用层接受后提交；INVALID/REJECTED 不改变应用。START 只使能，STOP 保留故障，CLEAR_FAULT 仅回停止；控制计算仍在周期 step。主机分发 30、旧协议 96、MotionApp 108 项通过。

下一完整功能在既有两模块内增加返回路径：uart_command_build_ack 将请求与 C 结果构造为普通 UartFrame，uart_protocol_encode_frame 再编码成字节；不新增任务/队列，不再执行命令。ACK 载荷只有原命令和显式结果码，状态快照另行实现。两个核心函数仍待用户填写，新目标 32 项 PENDING。[契约](uart_ack.md)。

## 2026-11-24：ACK 返回路径验收与快照容器准备

用户完成 ACK 显式结果映射与局部提交，uart_ack_demo 32 项通过；分发 30、完整帧 32、分帧 21、命令长度 18、位置解码 25、MotionApp 108 均保持通过，共 266 项 C 断言，无编译警告。 接收帧经分发得到结果后，build_ack 生成普通 UartFrame，再由 encode_frame 生成固定字节，未再次执行命令或控制周期。未知/长度错误请求可返回 INVALID；ACK 不再生成 ACK。

下一完整模块在 MotionApp 末尾增加 MotionSample（反馈位置/速度、请求电压、有效标志），通过 MotionStatus 和只读 getter 输出当前状态/目标及保存数据。header/容器/getter 占位已提供；现有生命周期函数保持原样，缓存维护由用户完成。不得为查询再算 PI。新 36 项 PENDING。[契约](motion_status.md)。

## 2026-11-24：状态快照接口已完成主机验收

按用户明确授权补齐应用生命周期中的快照维护和只读 getter，并修正用户采样分支的提前返回。状态快照36项、旧C回归266项全部通过，共302项；Python启停8、通信故障7、反馈异常8项全部通过，共23项，相关CMake构建无警告。 MotionSample保存最近反馈和请求电压；当前state/fault/target/applied仍由MotionApp原字段持有，getter组合成独立MotionStatus。step在各状态分支前成对采样，任一非有限值只更新有效标记并保留旧数值；异常控制流程继续负责故障和输出清零。

start和clear_fault通过全部条件后才采样，失败不修改缓存；stop不伪造新反馈。getter仅赋值复制，不调用有状态控制器。下一状态帧消费该输出，不为遥测重算PI；尚未实现GET_STATUS状态字节或并发任务间发布。

## 2026-11-24：GET_STATUS 状态应答完整练习准备

已准备GET_STATUS状态帧和统一请求入口两个占位函数、重复入口/字段检查、40项测试及CMake目标；新uart_status_demo为PENDING/退出2，0项执行。旧302项C检查通过，无编译警告；19条Python独立黄金向量经既有C解码器核对通过。 build_status只读MotionStatus并输出UartFrame；process_request连接execute一次、get_status、状态/ACK构造，最后由既有encode_frame生成字节。两种核心均留用户实现。

成功GET_STATUS返回一帧0x81 STATUS，坏查询/非法请求返回INVALID ACK，应用拒绝返回REJECTED ACK；过滤0x80/0x81响应避免应答循环。缓存反馈来自getter，不从context额外采样或计算PI。没有新增任务、队列、UART驱动或计时器。[契约](uart_status.md)。

## 2026-11-24：状态应答链路完成与通信计时接口

统一入口process_request已验收：execute一次，GET_STATUS/OK经只读getter和build_status生成STATUS；其余结果经build_ack生成ACK；局部对象成功后提交。查询不运行控制周期或推进积分。40项新检查及302项回归通过。

下一练习独立CommWatchdog仅持有间隔、最近有效时刻和首消息标志，调用方提供uint32毫秒时刻；is_healthy的结果将交给既有communication_ok入口。协议是否有效由调用方判断，故障锁存仍由MotionApp负责。模块核心尚为占位，26项PENDING；主机deliver只是测试适配，尚无生产UART/RTOS连接。

## 2026-11-24：通信计时验收与服务连接框架

CommWatchdog三个函数已由用户完成，26项计时/应用组合测试和342项旧回归通过。无符号差值查询不改变时刻，未见首消息不健康，到期交给原MotionApp故障流程。

下一UartService仅组合现有parser和watchdog，MotionApp仍由外部持有。每个字节经stream_feed->process_request->encode_frame形成发送字节；有效结果成功编码后保活，命令上下文使用当前watchdog健康。周期控制独立查健康并调用step，查询读取MotionStatus缓存，不推进PI。服务两个核心函数尚为占位，24项PENDING；详见uart_service.md，不代表实际UART或并发调度完成。

## 2026-11-24：UART服务连接完成（主机）

receive_byte的入口保持逐字节；UartService.parser保存跨调用候选，stream_feed为false时立即NO_REPLY，只有完整且CRC正确才进入一次process_request。应答对象reply经encode_frame生成ACK/STATUS完整字节；其行为与输入解帧方向相反，不会重新执行请求。有效请求在成功编码后保活，INVALID ACK仍输出但不刷新时刻。

按用户授权补齐尾部逻辑，保留输入context中的当前反馈，只用watchdog替换通信健康；应用及控制仍由调用方顺序驱动。服务27项及旧368项通过。只读查询不运行step；半帧超时/内部回扫、实际串口发送和跨任务同步仍未实现。下一练习处理半帧过期与恢复。

## 2026-11-24：STM32目标执行路径确定（待生成/运行）

固件独立于PC构建，输出目录firmware/stm32。两个业务任务：ControlTask唯一持有MotionApp、UartService和轻量模型，有界处理RX并按10ms目标周期运行控制；UartTxTask从后续发送队列取得应答副本并持有发送缓冲至DMA完成。ISR只做接收/发送事件，不运行协议/PI。避免让通信和控制任务同时调用现有会修改app的服务。

USART2使用RX循环DMA/TX普通DMA，HAL tick用TIM4、RTOS用SysTick。板上模型离散方法、接收预算/溢出策略、队列容量与时序验收仍待实现前固定；本轮只给CubeMX配置，尚无固件链接/板上运行。七个纯C模块的ARM对象编译通过，详见stm32_bringup.md。

## 2026-11-25：独立ARM固件构建接入

用户生成firmware/PID_Motor_ContolSystem，固件CMake直接引用../../src中的七个可复用C源文件及头文件；PC的demo/DLL目标不进入固件，根CMake与核心源文件保持。uart_transport.c/.h定义真实收发边界，目前仅TODO骨架；没有改写生成的freertos.c任务体。

下一实现固定所有权：ControlTask唯一持有app/service/模型；RX ISR只复制新增DMA片段到单读单写流缓冲；完整回复副本经队列交给UartTxTask；TX完成信号量保证发送缓存生命周期。采用这些机制分别解决字节积压、帧排队和异步完成问题，不添加共享app互斥锁。完整步骤见[实板收发练习](stm32_uart_transport.md)。架构目标不代表运行验证。

## 2026-11-28：UART通道初始化生命周期

start由ControlTask初始化路径调用一次；当前尚未接入任务。对象已存在则拒绝重入且保留通道；创建失败按已取得资源清理；DMA启动失败先用同步AbortReceive确认停止再删除对象，中止失败进入Error_Handler并保留对象；成功保持DMA、流缓冲和信号量供后续调用。只完成初始化函数，read/send及ISR业务待实现，不代表整条UART链路已运行。

## 2026-11-28：非阻塞RX读取边界

read由ControlTask单一读取路径调用，从rx_stream复制并消费最多capacity个字节，返回真实数量；参数非法、未初始化或溢出锁存均返回0。不解析协议、不读取DMA数组、不等待新数据。RX回调尚未实现，尚无真实字节写入流缓冲；下一项完成DMA新增片段到流缓冲的投递。

## 2026-11-29：RX回调已完成软件检查

RX回调从DMA新增区间复制到流缓冲，绕回先尾后头；尾部长度0时跳过尾部、仍复制头部。任一片段保存不足锁存溢出，停止后续交付；正常完成才提交rx_previous，统一portYIELD_FROM_ISR。回调无业务解析和app修改。13个替身接口场景通过，不证明实际中断顺序、DMA服务延迟或覆盖检测。下一实现TX完成通知，任务连接仍待做。

## 2026-11-29：发送函数审查与集成准备

send与TX完成回调初版已完成：仅发送任务使用，清旧通知后启动TX DMA，限时等待tx_done；超时先同步中止TX，成功停止后才归还缓存，中止失败进入既有Error_Handler。控制任务仍未连接，发送队列下一步创建。
