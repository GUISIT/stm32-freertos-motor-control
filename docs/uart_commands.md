# 完整练习：六种 UART 命令分发到 MotionApp

更新：2026-11-23。已有 96 项协议检查通过；新 uart_dispatch_demo 为 PENDING/退出 2，30 项待执行。一次完成整个函数，再统一审查和测试。

## 输入、输出与执行位置

只填写 src/uart_command.c 中的 uart_command_execute。重复的 NULL 与命令长度入口已提供。app 须已成功初始化；frame 是帧层已解出的 UartFrame；context 是反馈位置/速度、通信健康布尔量和位置上限的只读快照。

本函数由同一控制执行路径顺序调用。它选择已有应用 API，不计算 PI、不运行 step、不发 UART、不更新通信时间。主机测试直接调用它，后续 RTOS 再接命令提交路径。

## 三种处理结果

| 枚举 | 含义 | app 是否改变 |
| --- | --- | --- |
| UART_COMMAND_RESULT_INVALID | NULL、未知命令、长度错误、位置解包/范围失败 | 保持 |
| UART_COMMAND_RESULT_OK | 本次命令按约定处理 | 由命令决定 |
| UART_COMMAND_RESULT_REJECTED | 命令有效，但应用/健康条件拒绝 | 保持 |

枚举只是 C 层结果，线上应答编码尚未制定。请求合法不保证当前状态允许执行。

## 完整实现步骤

入口之后写 switch(frame->command)，一次实现以下六个分支及 default：

| 命令 | 调用与结果 |
| --- | --- |
| START | motion_app_start(app, context->measured_position_rad, context->measured_speed_rad_s, context->communication_ok)；true 返回 OK，false 返回 REJECTED |
| STOP | motion_app_stop(app)，返回 OK；已有 API 会保留故障锁存 |
| SET_POSITION | 局部 float 接结果；先 uart_protocol_decode_position(frame, context->max_abs_position_mrad, &局部位置)，失败 INVALID；成功再 motion_app_set_target，true 为 OK，false 为 REJECTED |
| CLEAR_FAULT | motion_app_clear_fault(app, 当前反馈位置, 当前反馈速度, communication_ok)；true 为 OK，false 为 REJECTED |
| HEARTBEAT | 返回 OK，不改 app |
| GET_STATUS | 返回 OK，不改 app；当前只接受查询，状态打包/发送在后续 |
| default | INVALID |

入口不统一拒绝非正位置上限或非法反馈，因为 STOP、HEARTBEAT、GET_STATUS 不依赖这些字段。SET_POSITION 的位置上限由解码函数检查；START/CLEAR_FAULT 的反馈和健康条件由现有应用接口检查。禁止自行修改 app->state/fault，避免绕过已有锁存/恢复规则。

START 不运行一拍控制；SET_POSITION 在线修改只保存目标，保留当前积分和电压。下一次周期 step 才使用新目标计算输出。STOP 清输出/积分但不清模型运动状态。CLEAR_FAULT 成功只回停止，再 START 才运行。

## 运行与验收

CLion 重载 CMake，选择 uart_dispatch_demo。当前占位 PENDING/退出 2；全部完成后应 30 项 PASS/退出 0。原四个协议入口应仍分别通过 25/32/21/18 项。

30 项检查覆盖正常目标/启动/下一周期更新、重复启动、在线反向目标、停止/重复停止、心跳/查询不变、未知或错误长度、位置超限/非法上限、通信和反馈拒绝、故障保持/清除/重新启动、STOP 不受坏反馈与上限影响、NULL、输入保持，以及一串固定位置帧+START 帧经流解析进入应用。测试工具已准备，不需逐拍手算。

本节不实现应答/状态编码或真实通信超时。communication_ok 仍由测试注入；GET_STATUS 返回 OK 不代表状态已经发出。完成后再布置下一完整功能。

## 2026-11-24 当前状态：主机分发已验收

六个业务分支已完成；SET_POSITION 经授权修正为局部解码、应用接受后提交。故障不同目标回归、完整链路及其余断言共 30 项通过，旧协议 96 与 MotionApp 108 保持通过。此前 PENDING 与 29/30 为历史状态。下一完整练习见 [ACK 与帧编码](uart_ack.md)，当前新目标 32 项 PENDING。
