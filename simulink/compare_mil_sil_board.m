%% PID_Motor_ContolSystem - MIL (Simulink) vs SIL (手写 C) vs STM32 实板三方对标
% 用法：在 MATLAB 命令行中（当前目录为 simulink/）运行：
%   compare_mil_sil_board
%
% 前提：请先在 Simulink 框图画布窗口按 Ctrl+S 保存 dc_motor_closed_loop_mil.slx。

clear; clc;
motor_params;

project_root = fileparts(pwd);
model_name   = 'dc_motor_closed_loop_mil';
sil_csv      = fullfile(project_root, 'output', 'position', 'verified_20261119', 'positive_step.csv');
board_csv    = fullfile(project_root, 'output', 'board_acceptance', '20261203_201135_closed-loop', 'status.csv');
out_png      = fullfile(pwd, 'mil_sil_board_comparison.png');

%% 1. 运行用户手搭的 Simulink MIL 模型并提取 Scope 三路信号 (i, w, theta)
load_system(model_name);
scope_blks = find_system(model_name, 'SearchDepth', 1, 'BlockType', 'Scope');
if isempty(scope_blks)
    error('未在 %s 顶层找到 Scope 模块，请确认已保存闭环模型。', model_name);
end
scope_blk = scope_blks{1};

% 核对模型是否已保存为闭环版本（应包含 DC MOTOR PLANT 子系统或控制器模块）
top_blks = find_system(model_name, 'SearchDepth', 1);
if numel(top_blks) <= 14 && any(contains(top_blks, 'int_i'))
    error(['磁盘上的 %s.slx 仍是旧的开环结构！\n' ...
           '请先切回 Simulink 框图窗口按 Ctrl+S 保存闭环模型，再重新运行本脚本。'], model_name);
end

% 临时打开 Scope 工作区记录（不改动你的 .slx 文件）
orig_log    = get_param(scope_blk, 'DataLogging');
orig_var    = get_param(scope_blk, 'DataLoggingVariableName');
orig_fmt    = get_param(scope_blk, 'DataLoggingSaveFormat');
cleanup_obj = onCleanup(@() restore_scope(scope_blk, orig_log, orig_var, orig_fmt));

set_param(scope_blk, ...
    'DataLogging', 'on', ...
    'DataLoggingVariableName', 'ScopeData', ...
    'DataLoggingSaveFormat', 'Dataset');

fprintf('[1/3] 正在运行 Simulink MIL 模型: %s ...\n', model_name);
simOut = sim(model_name, 'ReturnWorkspaceOutputs', 'on');
sd = simOut.get('ScopeData');

if isa(sd, 'Simulink.SimulationData.Dataset')
    sig1 = sd{1}.Values;
    sig2 = sd{2}.Values;
    sig3 = sd{3}.Values;
    t_mil     = double(sig1.Time(:));
    i_mil     = double(sig1.Data(:));
    w_mil     = double(sig2.Data(:));
    theta_mil = double(sig3.Data(:));
else
    t_mil     = double(sd.time(:));
    i_mil     = double(sd.signals(1).values(:));
    w_mil     = double(sd.signals(2).values(:));
    theta_mil = double(sd.signals(3).values(:));
end

%% 2. 读取 PC 端手写 C 控制器 SIL 数据 (src/position_controller.c + speed_controller.c)
fprintf('[2/3] 正在读取手写 C SIL 闭环数据: %s\n', sil_csv);
T_sil     = readtable(sil_csv);
t_sil     = double(T_sil.time_s);
theta_sil = double(T_sil.position_rad);
w_sil     = double(T_sil.speed_rad_s);
i_sil     = double(T_sil.current_a);

% 把 MIL 插值到 SIL 时间网格 (0..15s, 1ms)，计算逐点误差
theta_mil_on_sil = interp1(t_mil, theta_mil, t_sil, 'linear', 'extrap');
w_mil_on_sil     = interp1(t_mil, w_mil,     t_sil, 'linear', 'extrap');
i_mil_on_sil     = interp1(t_mil, i_mil,     t_sil, 'linear', 'extrap');

err_theta_mil_sil = theta_mil_on_sil - theta_sil;
err_w_mil_sil     = w_mil_on_sil - w_sil;
err_i_mil_sil     = i_mil_on_sil - i_sil;

%% 3. 读取 STM32 真板子串口验收数据 (+1 rad 阶跃段，对齐到 t = 0.5 s)
fprintf('[3/3] 正在读取 STM32 实板串口日志: %s\n', board_csv);
T_brd = readtable(board_csv, 'TextType', 'string');
mask  = (T_brd.phase == "step_pos_1");
T_b1  = T_brd(mask, :);

% 实板首拍 step_pos_1 对应阶跃开始时刻，对齐到 t_step_s = 0.5 s
t_brd     = double(T_b1.t_s) - double(T_b1.t_s(1)) + t_step_s;
theta_brd = double(T_b1.position_rad);
w_brd     = double(T_b1.speed_rad_s);

% 计算 STM32 实板与 Simulink MIL 在实板采样时刻的偏差
theta_mil_on_brd = interp1(t_mil, theta_mil, t_brd, 'linear', 'extrap');
w_mil_on_brd     = interp1(t_mil, w_mil,     t_brd, 'linear', 'extrap');
err_theta_brd    = theta_brd - theta_mil_on_brd;
err_w_brd        = w_brd - w_mil_on_brd;

%% 4. 打印定量对标摘要
fprintf('\n================ MIL vs 手写 C SIL vs STM32 实板 定量对标 ================\n');
fprintf('  Simulink MIL 终值 (t=15s) : pos = %.6f rad, speed = %.6f rad/s, peak_w = %.6f rad/s\n', ...
    theta_mil(end), w_mil(end), max(w_mil));
fprintf('  手写 C SIL   终值 (t=15s) : pos = %.6f rad, speed = %.6f rad/s, peak_w = %.6f rad/s\n', ...
    theta_sil(end), w_sil(end), max(w_sil));
fprintf('  STM32 实板   末点 (t=%.2fs): pos = %.6f rad, speed = %.6f rad/s, peak_w = %.6f rad/s\n', ...
    t_brd(end), theta_brd(end), w_brd(end), max(w_brd));
fprintf('--------------------------------------------------------------------------\n');
fprintf('  [MIL vs 手写 C SIL] 最大绝对位置差 : %.6f rad  | 末态差 : %.6f rad\n', ...
    max(abs(err_theta_mil_sil)), abs(err_theta_mil_sil(end)));
fprintf('  [MIL vs 手写 C SIL] 最大绝对速度差 : %.6f rad/s\n', max(abs(err_w_mil_sil)));
fprintf('  [MIL vs 手写 C SIL] 最大绝对电流差 : %.6f A\n', max(abs(err_i_mil_sil)));
fprintf('  [STM32 实板 vs MIL] 采样点最大位置差: %.6f rad  | 最大速度差: %.6f rad/s\n', ...
    max(abs(err_theta_brd)), max(abs(err_w_brd)));
fprintf('  说明：STM32 实板为 100ms PC 串口采样时间戳 + 板上 1ms 显式 Euler 轻量模型，\n');
fprintf('        因此存在毫秒级串口时间对齐偏移与 Euler/RK4 离散微差。\n');
fprintf('==========================================================================\n');

%% 5. 绘制三方对标图并导出 PNG
fig = figure('Name', 'MIL vs SIL vs STM32 Board Comparison', ...
    'Color', 'w', 'Position', [100, 80, 960, 760]);

% 子图 1：位置响应
subplot(3, 1, 1);
plot(t_mil, theta_mil, '-',  'LineWidth', 2.0, 'DisplayName', 'Simulink MIL (10ms 离散)'); hold on;
plot(t_sil, theta_sil, '--', 'LineWidth', 1.8, 'DisplayName', '手写 C SIL (position\_controller.c)');
plot(t_brd, theta_brd, 'o',  'MarkerSize', 4.5, 'DisplayName', 'STM32 实板串口实测 (COM3)');
yline(1.0, ':', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');
grid on; ylabel('位置 \theta (rad)');
title('单轴位置双环：Simulink MIL vs 手写 C SIL vs STM32 实板三方对标 (+1 rad 阶跃)');
legend('Location', 'southeast');
xlim([0, 15]); ylim([-0.05, 1.12]);

% 子图 2：速度响应
subplot(3, 1, 2);
plot(t_mil, w_mil, '-',  'LineWidth', 2.0, 'DisplayName', 'Simulink MIL'); hold on;
plot(t_sil, w_sil, '--', 'LineWidth', 1.8, 'DisplayName', '手写 C SIL');
plot(t_brd, w_brd, 'o',  'MarkerSize', 4.5, 'DisplayName', 'STM32 实板');
grid on; ylabel('速度 \omega (rad/s)');
legend('Location', 'northeast');
xlim([0, 15]);

% 子图 3：MIL - 手写 C SIL 位置误差
subplot(3, 1, 3);
plot(t_sil, err_theta_mil_sil * 1000.0, 'LineWidth', 1.6, 'Color', [0.85 0.33 0.10]);
grid on; xlabel('时间 t (s)'); ylabel('MIL - SIL 误差 (mrad)');
title(sprintf('Simulink MIL 与手写 C SIL 位置差（最大绝对差 = %.3f mrad）', ...
    max(abs(err_theta_mil_sil)) * 1000.0));
xlim([0, 15]);

exportgraphics(fig, out_png, 'Resolution', 180);
fprintf('[OK] 三方对标图已保存: %s\n', out_png);

function restore_scope(blk, log_val, var_val, fmt_val)
    try
        set_param(blk, ...
            'DataLogging', log_val, ...
            'DataLoggingVariableName', var_val, ...
            'DataLoggingSaveFormat', fmt_val);
    catch
    end
end
