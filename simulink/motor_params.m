%% PID_Motor_ContolSystem - Simulink 统一参数脚本（与 PC/STM32 模型保持一致）
% 在 MATLAB 命令行执行: motor_params
% 作用：把电机物理参数、仿真步长、控制器参数加载到 Base Workspace，
%       Simulink 模型模块内只填变量名，不写死魔法数字。

%% 1. 教学有刷直流电机参数（与 sim/motor_model.py 及 src/motor_model.c 一致）
R  = 2.0;    % 电枢电阻 [ohm]
L  = 0.5;    % 电枢电感 [H]
Kt = 0.1;    % 转矩常数 [N*m/A]
Ke = 0.1;    % 反电动势常数 [V/(rad/s)]
J  = 0.02;   % 转动惯量 [kg*m^2]
b  = 0.2;    % 粘性阻尼系数 [N*m/(rad/s)]

%% 2. 仿真与控制周期参数
Ts_model = 0.001;  % 电机连续模型的固定积分步长（1 ms，对应 Python RK4）
Ts_ctrl  = 0.01;   % 离散控制器的采样周期（10 ms，对应 FreeRTOS ControlTask）

%% 3. 第一节开环实验激励参数
u_step_v = 6.0;    % 开环阶跃电压 [V]
t_step_s = 0.5;    % 阶跃时刻 [s]
t_stop_s = 5.0;    % 仿真总时长 [s]

%% 4. 第二节双环控制器参数（预留，与 STM32 固件配置一致）
Kp_pos        = 0.5;   % 位置外环比例增益 [1/s]
Kp_spd        = 2.0;   % 速度内环比例增益 [V/(rad/s)]
Ki_spd        = 8.0;   % 速度内环积分增益 [V/rad]
speed_limit   = 0.8;   % 目标速度限幅 [rad/s]
voltage_limit = 6.0;   % 输出电压限幅 [V]

%% 5. 理论稳态参考值（零负载下：u = (R*b/Kt + Ke) * w_ss）
w_ss_expected = u_step_v / (R * b / Kt + Ke);
fprintf('[motor_params] 参数已加载到 Workspace。\n');
fprintf('  开环 %.1f V 理论稳态速度: %.6f rad/s (t=5s 参考约 1.4634 rad/s, 位置约 6.0857 rad)\n', ...
    u_step_v, w_ss_expected);
