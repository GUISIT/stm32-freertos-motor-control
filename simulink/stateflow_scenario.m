%% PID_Motor_ContolSystem - Stateflow 三态安全状态机测试剧本 (18 s)
% 在 MATLAB 命令行执行: stateflow_scenario
% 作用：加载电机与控制参数，并生成 4 路离散命令/健康激励 timeseries，
%       供 dc_motor_stateflow.slx 中的 From Workspace 模块直接读取。
%
% 时间线（复现 motion_app_fault_demo 全部安全规则）：
%   0.5 s : cmd_start=1              -> STOPPED -> RUNNING（开始向 +1 rad 运动）
%   2.0 s : comm_ok=0（断联）         -> RUNNING -> FAULT（立即清零电压与积分并锁存）
%   3.0 s : cmd_clear=1（仍断联）     -> 拒绝清除，保持 FAULT
%   4.0 s : comm_ok=1（通信恢复）     -> 依然锁存 FAULT（不能自动恢复）
%   5.0 s : cmd_start=1（故障态启动） -> 拒绝直接启动，保持 FAULT
%   6.0 s : cmd_clear=1（显式清故障） -> FAULT -> STOPPED（仍保持零输出）
%   8.0 s : cmd_start=1（再次启动）   -> STOPPED -> RUNNING（继续收敛到 +1 rad）
%  15.0 s : cmd_stop=1（正常停机）    -> RUNNING -> STOPPED（输出归零）

motor_params;
t_sf_stop = 18.0;

t_vec = (0:Ts_ctrl:t_sf_stop)';

cmd_start_val = double((t_vec >= 0.5 & t_vec < 0.7) | ...
                       (t_vec >= 5.0 & t_vec < 5.2) | ...
                       (t_vec >= 8.0 & t_vec < 8.2));

cmd_stop_val  = double(t_vec >= 15.0 & t_vec < 15.2);

cmd_clear_val = double((t_vec >= 3.0 & t_vec < 3.2) | ...
                       (t_vec >= 6.0 & t_vec < 6.2));

comm_ok_val   = double(~(t_vec >= 2.0 & t_vec < 4.0));

% 使用 timeseries（Zero-Order Hold 友好），From Workspace 填变量名即可
cmd_start_ts = timeseries(cmd_start_val, t_vec);
cmd_stop_ts  = timeseries(cmd_stop_val,  t_vec);
cmd_clear_ts = timeseries(cmd_clear_val, t_vec);
comm_ok_ts   = timeseries(comm_ok_val,   t_vec);

fprintf('[stateflow_scenario] 18 s 故障锁存与恢复剧本已加载到 Workspace。\n');
fprintf('  变量: cmd_start_ts, cmd_stop_ts, cmd_clear_ts, comm_ok_ts, t_sf_stop=%.1f s\n', t_sf_stop);
