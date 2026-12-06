# 完整练习：控制状态快照的保存与只读查询

更新：2026-11-24。上一 ACK/帧编码 32 项及旧 C 回归 234 项已通过；本练习 motion_status_demo 已36项PASS/退出0；旧266项及23项Python回归保持通过。

## 为什么现在做快照

ACK 只能说明命令处理结果。后续 GET_STATUS 需要看到目标/反馈位置、速度、请求电压与实际电压。当前 step 的局部 PositionControllerOutput 在返回后结束生命周期，必须在这一次成功控制更新时保存所需结果。读取时只能复制，不能再次调用 update/step；否则一次查询就会额外累计一拍积分。

这轮完整工作是保存缓存、维护各生命周期路径和实现只读 getter。协议编码沿用已完成模块，状态报文字段/编码在下一完整功能实现；GET_STATUS 当前仍只返回 ACK，不宣称已发送状态。

## 输入输出与连接

~~~text
模型反馈 -> motion_app_step（周期调用）
                    |
              控制器 output
                    |
          保存到 app.sample / app.voltage_applied_v
                    |
       motion_app_get_status(app, &status)
                    |
          独立的 MotionStatus 输出对象
                    |
          后续 GET_STATUS 状态帧编码
~~~

| 接口 | 输入 | 输出/影响 |
| --- | --- | --- |
| motion_app_step | app、反馈位置/速度、通信健康 | 按原状态机处理，同时维护本次反馈与电压缓存 |
| motion_app_start / clear_fault | 原有参数 | 仅成功后采纳传入的反馈，电压仍为零 |
| motion_app_stop | app | 清积分和两种电压，保留反馈及有效标志 |
| motion_app_get_status | const app | 成功填写独立 status，返回 true；不修改 app |

## 已提供的对象与分工

motion_app.h 已提供 MotionSample、MotionStatus，并在 MotionApp 末尾增加 sample。Python ctypes 同步更新且 C/Python 大小/偏移已核对，现有 8 项启停仿真兼容性检查通过。用户不需要重新设计结构体布局。

MotionSample 只缓存三个 float 和一个 bool：

- measured_position_rad：最近一组有效反馈的位置。
- measured_speed_rad_s：同一组有效反馈的速度。
- voltage_requested_v：本次成功控制更新的请求电压；停止/故障为零。
- feedback_valid：最近一次采样的两个反馈均有限；无采样/非法采样为 false。

MotionStatus 输出当前 state/fault/target、缓存反馈、请求电压、app.voltage_applied_v 和 feedback_valid。状态/目标来自当前命令状态；在线修改目标后，旧控制输出保留到下一拍。这一标志只检查数值有限，不计时。

## 一次完成全部实现步骤

### 1. 先完成 getter，明确数据来自哪里

入口 NULL 已提供。函数输入 app 只读，status 是不与 app 重叠的独立输出对象。

定义局部 MotionStatus next={0}，将八个字段逐一赋值：

| 输出字段 | 来源 |
| --- | --- |
| state | app->state |
| fault | app->fault |
| target_position_rad | app->target_position_rad |
| measured_position_rad | app->sample.measured_position_rad |
| measured_speed_rad_s | app->sample.measured_speed_rad_s |
| voltage_requested_v | app->sample.voltage_requested_v |
| voltage_applied_v | app->voltage_applied_v |
| feedback_valid | app->sample.feedback_valid |

最后 *status=next，返回 true。不要调用 update、step、reset、start 或 clear_fault。这里得到的是一个独立副本。

### 2. init 与目标设置

现有 init 使用局部 MotionApp init_app={0}，已经能把 sample 数值清零、feedback_valid 设 false，无需机械重复赋值。初始化失败仍保持整个旧对象。

set_target 不改 sample：新目标先保存，积分/电压和旧反馈等下一拍。目标改变不代表出现了新反馈。

### 3. 在每一拍入口记录反馈，停止/故障也要记录

放在 motion_app_step 的 app==NULL 检查之后、STOPPED/FAULT/RUNNING 分支之前：

- 两个输入都 isfinite：一起保存位置和速度，feedback_valid=true。
- 任意一个非法：只写 feedback_valid=false；两个旧数值都保留，避免混合不同拍数据或把 NaN 传播到状态输出。
- 这里只记录，不提前返回。后续继续执行原状态机：STOPPED 的非法反馈仍按原规则返回 true；RUNNING 会进入反馈故障；FAULT 不因健康输入自动恢复。

所以 STOPPED/FAULT 也能看到模型继续运动。停止不等于把反馈位置/速度清零。

### 4. 控制更新成功时保存请求电压，异常路径清零

在 position_controller_update 成功后的同一个分支，既保存 output.voltage_applied_v，也保存 output.voltage_requested_v 到 sample。不要在 update 失败时发布局部 output。

在 motion_app_stop 中增加 sample.voltage_requested_v=0。该函数继续保留反馈数值/有效标志，以及原有的故障锁存行为。

step 的 STOPPED、FAULT 两个提前返回分支也要将 sample.voltage_requested_v 置零，因为它们当前没有调用 stop。RUNNING 的通信/反馈/控制失败都已调用 stop，可复用它统一清零。积分及实际电压仍按现有逻辑处理。

### 5. START 和 CLEAR_FAULT 只在成功后采纳反馈

start：通过所有原有检查后，保存这次有限反馈并置 feedback_valid=true；请求/实际电压均为零，不调用控制更新。

clear_fault：原检查和试算全部通过后，保存传入的有限反馈并置 feedback_valid=true，最终仍回 STOPPED，两种电压为零。probe_output 只用于判断能否恢复，不能发布它的请求电压或积分。

失败的 START/CLEAR_FAULT 不得提前采样，必须保持完整 app。STOP 没有新反馈输入，因此它本身只清输出，不改反馈和 feedback_valid。

## 两条关键验证

正常首拍：配置位置 Kp=.5、速度 Kp=2/Ki=8、dt=.01，目标1、反馈位置.3、速度.2、初始积分0：
位置误差.7 -> 参考速度.35 -> 速度误差.15 -> P=.3、I=.012 -> 请求/实际电压均为.312 V。

限压首拍：目标10、反馈0、速度0、限速.8、限压1，初始积分0：
参考速度.8 -> P=1.6，抗饱和拒绝候选积分 -> 请求1.6 V、实际1 V。
读状态应同时看到这两个不同值；读20次后积分/输出必须保持。

注意测试先 START 再 step，START 本身不累计积分。CLEAR_FAULT 的试算结果不得冒充本拍实际运行输出。

## 一次性验收

CLion 重载 CMake，运行 motion_status_demo。当前已36 PASS/退出0；初始占位PENDING/退出2属于历史状态。

36 项覆盖：初态/目标/START/正常两拍、连续读取不改变积分、在线目标保留旧电压、停止后反馈更新、NaN/Inf 成对保持与恢复、NULL/拒绝保持、请求与实际电压不同、通信故障/反馈故障/控制失败、故障状态仍采样且不自动恢复、成功/失败清故障与试算不发布、多实例、输出副本独立、重新初始化、重复启动。

旧 C 回归仍应 266 项通过；Python 启停仿真兼容性仍应 8 项通过。现有测试、状态机和控制算法不需要重写，完成上述全部路径后统一检查。

本节不添加任务/队列，不访问 UART 外设，不实现通信超时或状态线上编码；同一控制执行路径持有 app。后续 RTOS 再采用明确的快照传递机制，当前无并发读取保证。

## 2026-11-24 当前实现与分工

用户完成正常采样和成功控制输出保存；助手按明确授权补齐生命周期/getter，并将非法采样的提前return改为仅标无效后继续状态机。原36项全部执行通过；旧266项C和23项Python检查通过。Python getter签名已注册，结构体布局保持。本节仅主机快照查询完成；下一完整功能是GET_STATUS状态帧编码，当前线上仍只返回ACK。
