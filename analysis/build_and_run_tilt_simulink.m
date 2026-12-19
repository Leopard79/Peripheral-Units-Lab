%% build_and_run_tilt_simulink.m
% بناء نموذج Simulink لمحور Tilt (سيرفو MG90S) آلياً والتحقق من مطابقته لملفات CSV
clear; clc; close all;

% 1. تحميل المتغيرات والبيانات العملية إلى Workspace
load_tilt_vars;

mdl = 'tilt_openloop';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if isfile([mdl '.slx'])
    delete([mdl '.slx']);
end

new_system(mdl);
open_system(mdl);

% إعدادات المحلّل (مطابقة لـ pan_openloop.slx)
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver',     'ode4', ...
    'FixedStep',  '0.001', ...
    'StartTime',  '0', ...
    'StopTime',   't_sim_end');

%% 2. بناء النظام الفرعي Tilt_Plant (الدخل: theta_cmd [deg] -> الخرج: y_px [px])
sub = [mdl '/Tilt_Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', [240 120 390 210]);

% حذف السلك الافتراضي داخل الـ Subsystem
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'],  'Name', 'theta_cmd_deg', 'Position', [30 133 60 147]);
set_param([sub '/Out1'], 'Name', 'y_px_clean',    'Position', [840 133 870 147]);

% أ) Saturation: حدود الزاوية الآمنة للسيرفو (±45° حول المنتصف)
add_block('simulink/Discontinuities/Saturation', [sub '/Sat_Angle'], ...
    'UpperLimit', 'theta_max_tilt', ...
    'LowerLimit', 'theta_min_tilt', ...
    'Position',   [110 125 145 155]);

% ب) Rate Limiter: السرعة القصوى للـ MG90S تحت الحمل (±350 deg/s)
add_block('simulink/Discontinuities/Rate Limiter', [sub '/RateLim_Servo'], ...
    'RisingSlewLimit',  'w_max_tilt', ...
    'FallingSlewLimit', '-w_max_tilt', ...
    'Position',         [195 125 230 155]);

% ج) ديناميكية الدرجة الأولى للسيرفو: 1 / (tau_tilt*s + 1)
add_block('simulink/Continuous/Transfer Fcn', [sub '/Servo_Dynamics'], ...
    'Numerator',   '[1]', ...
    'Denominator', '[tau_tilt 1]', ...
    'Position',    [285 122 375 158]);

% د) فرع Backlash الاختياري (يُفعّل بـ USE_BACKLASH = 1، ويُعزل بـ 0 لأجل PID Tuner)
add_block('simulink/Discontinuities/Backlash', [sub '/MG90S_Backlash'], ...
    'BacklashWidth', 'backlash_deg', ...
    'InitialOutput', '0', ...
    'Position',      [440 75 475 105]);

add_block('simulink/Sources/Constant', [sub '/Use_Backlash_Flag'], ...
    'Value',    'USE_BACKLASH', ...
    'Position', [435 127 480 153]);

add_block('simulink/Signal Routing/Switch', [sub '/Backlash_Switch'], ...
    'Criteria',  'u2 >= Threshold', ...
    'Threshold', '0.5', ...
    'Position',  [540 115 575 165]);

% هـ) الكسب العمودي Ky (px/deg)
add_block('simulink/Math Operations/Gain', [sub '/Gain_Ky'], ...
    'Gain',     'K_y', ...
    'Position', [630 125 680 155]);

% و) التأخير الصافي للنظام Td_tilt = 0.111 s
add_block('simulink/Continuous/Transport Delay', [sub '/Transport_Delay'], ...
    'DelayTime',     'Td_tilt', ...
    'InitialOutput', '0', ...
    'Position',      [735 125 775 155]);

% توصيل أسلاك Tilt_Plant
add_line(sub, 'theta_cmd_deg/1',     'Sat_Angle/1',        'autorouting', 'on');
add_line(sub, 'Sat_Angle/1',         'RateLim_Servo/1',    'autorouting', 'on');
add_line(sub, 'RateLim_Servo/1',     'Servo_Dynamics/1',   'autorouting', 'on');
add_line(sub, 'Servo_Dynamics/1',    'MG90S_Backlash/1',   'autorouting', 'on');
add_line(sub, 'MG90S_Backlash/1',    'Backlash_Switch/1',  'autorouting', 'on');
add_line(sub, 'Use_Backlash_Flag/1', 'Backlash_Switch/2',  'autorouting', 'on');
add_line(sub, 'Servo_Dynamics/1',    'Backlash_Switch/3',  'autorouting', 'on');
add_line(sub, 'Backlash_Switch/1',   'Gain_Ky/1',          'autorouting', 'on');
add_line(sub, 'Gain_Ky/1',           'Transport_Delay/1',  'autorouting', 'on');
add_line(sub, 'Transport_Delay/1',   'y_px_clean/1',       'autorouting', 'on');

%% 3. بناء المستوى الأعلى (الحلقة المفتوحة للتحقق + الضجيج + التخزين)
add_block('simulink/Sources/Step', [mdl '/Step_Theta_Cmd'], ...
    'Time',       '0', ...
    'Before',     '0', ...
    'After',      'step_deg_test', ...
    'SampleTime', '0', ...
    'Position',   [90 150 125 180]);

add_block('simulink/Sources/Random Number', [mdl '/YOLO_Noise_Y'], ...
    'Mean',       '0', ...
    'Variance',   'R_y', ...
    'Seed',       '42', ...
    'SampleTime', 'Ts_cam', ...
    'Position',   [455 240 490 270]);

add_block('simulink/Math Operations/Sum', [mdl '/Sum_Noise'], ...
    'Inputs',   '|++', ...
    'Position', [545 155 565 175]);

add_block('simulink/Sinks/To Workspace', [mdl '/ToWS_Clean'], ...
    'VariableName', 'y_tilt_clean', ...
    'SaveFormat',   'Timeseries', ...
    'Position',     [625 90 715 120]);

add_block('simulink/Sinks/To Workspace', [mdl '/ToWS_Noisy'], ...
    'VariableName', 'y_tilt_noisy', ...
    'SaveFormat',   'Timeseries', ...
    'Position',     [625 150 715 180]);

add_block('simulink/Signal Routing/Mux', [mdl '/Mux_Scope'], ...
    'Inputs',   '2', ...
    'Position', [625 221 630 259]);

add_block('simulink/Sinks/Scope', [mdl '/Scope_Tilt'], ...
    'Position', [680 224 715 256]);

% توصيل المستوى الأعلى
add_line(mdl, 'Step_Theta_Cmd/1', 'Tilt_Plant/1', 'autorouting', 'on');
add_line(mdl, 'Tilt_Plant/1',     'ToWS_Clean/1', 'autorouting', 'on');
add_line(mdl, 'Tilt_Plant/1',     'Sum_Noise/1',  'autorouting', 'on');
add_line(mdl, 'YOLO_Noise_Y/1',   'Sum_Noise/2',  'autorouting', 'on');
add_line(mdl, 'Sum_Noise/1',      'ToWS_Noisy/1', 'autorouting', 'on');
add_line(mdl, 'Tilt_Plant/1',     'Mux_Scope/1',  'autorouting', 'on');
add_line(mdl, 'Sum_Noise/1',      'Mux_Scope/2',  'autorouting', 'on');
add_line(mdl, 'Mux_Scope/1',      'Scope_Tilt/1', 'autorouting', 'on');

save_system(mdl);
fprintf('[Simulink] تم بناء وحفظ النموذج: %s.slx\n', mdl);

%% 4. تشغيل محاكاة التحقق ومقارنتها مع ملفات CSV العملية
% (أ) اختبار الخطوة الكبيرة (+10° و -10°) بدون Backlash
assignin('base', 'step_deg_test', 10.0);
assignin('base', 'USE_BACKLASH',  0);
out10 = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
ts10_clean = out10.get('y_tilt_clean');
ts10_noisy = out10.get('y_tilt_noisy');

% (ب) اختبار الخطوات الصغيرة (+2° و +0.5°) مع تفعيل Backlash = 1.2°
assignin('base', 'USE_BACKLASH',  1);
assignin('base', 'step_deg_test', 2.0);
out2 = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
ts2_clean = out2.get('y_tilt_clean');

assignin('base', 'step_deg_test', 0.5);
out05 = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
ts05_clean = out05.get('y_tilt_clean');

% إعادة القيم الافتراضية ليبقى النموذج جاهزاً للـ Model Linearizer / PID Tuner
assignin('base', 'step_deg_test', 10.0);
assignin('base', 'USE_BACKLASH',  0);

%% 5. حساب دقة المطابقة (RMSE و R^2) ورسم المقارنة
figure('Name', 'MG90S Tilt Open-Loop Validation', 'Position', [100 100 1150 480]);

% --- اللوحة 1: خطوة ±10° ---
subplot(1, 2, 1); hold on; grid on;
plot(ts10_clean.Time * 1000, ts10_clean.Data, 'k-', 'LineWidth', 2.0, 'DisplayName', 'Simulink Clean (FOPDT)');
plot(ts10_noisy.Time * 1000, ts10_noisy.Data, 'c-', 'LineWidth', 0.8, 'DisplayName', 'Simulink + YOLO Noise');

if exist('exp_plus10', 'var')
    t_p = exp_plus10.time_sec;
    y_p = abs(exp_plus10.delta_y_px);
    plot(t_p * 1000, y_p, 'bo-', 'MarkerSize', 4, 'DisplayName', 'Measured |Δy| (+10°)');
    y_sim_p = interp1(ts10_clean.Time, ts10_clean.Data, t_p, 'linear', 'extrap');
    rmse_p = sqrt(mean((y_p - y_sim_p).^2));
    r2_p   = 1 - sum((y_p - y_sim_p).^2) / sum((y_p - mean(y_p)).^2);
    fprintf('  [Validation +10°]  RMSE = %.2f px | R^2 = %.4f\n', rmse_p, r2_p);
end

if exist('exp_return0', 'var')
    t_r = exp_return0.time_sec;
    y_r = abs(exp_return0.delta_y_px);
    plot(t_r * 1000, y_r, 'gs-', 'MarkerSize', 4, 'DisplayName', 'Measured |Δy| (return 0°)');
    y_sim_r = interp1(ts10_clean.Time, ts10_clean.Data, t_r, 'linear', 'extrap');
    rmse_r = sqrt(mean((y_r - y_sim_r).^2));
    r2_r   = 1 - sum((y_r - y_sim_r).^2) / sum((y_r - mean(y_r)).^2);
    fprintf('  [Validation -10°]  RMSE = %.2f px | R^2 = %.4f\n', rmse_r, r2_r);
end

xlabel('Time (ms)'); ylabel('|Δy| (px)');
title('Tilt Open-Loop Validation (±10° Step | MG90S)');
xlim([0 900]); legend('Location', 'southeast');

% --- اللوحة 2: الخطوات الصغيرة مع تفعيل Backlash ---
subplot(1, 2, 2); hold on; grid on;
plot(ts2_clean.Time * 1000,  ts2_clean.Data,  'k--', 'LineWidth', 1.8, 'DisplayName', 'Simulink +2° (Backlash=1.2°)');
plot(ts05_clean.Time * 1000, ts05_clean.Data, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Simulink +0.5° (Deadband)');

if exist('exp_step2', 'var')
    t_2 = exp_step2.time_sec;
    y_2 = abs(exp_step2.delta_y_px);
    plot(t_2 * 1000, y_2, 'bo-', 'MarkerSize', 4, 'DisplayName', 'Measured |Δy| (+2°)');
    y_sim_2 = interp1(ts2_clean.Time, ts2_clean.Data, t_2, 'linear', 'extrap');
    rmse_2 = sqrt(mean((y_2 - y_sim_2).^2));
    fprintf('  [Validation +2° w/ Backlash] RMSE = %.2f px\n', rmse_2);
end

if exist('exp_step0_5', 'var')
    plot(exp_step0_5.time_sec * 1000, abs(exp_step0_5.delta_y_px), 'r^-', ...
        'MarkerSize', 4, 'DisplayName', 'Measured |Δy| (+0.5°)');
end

xlabel('Time (ms)'); ylabel('|Δy| (px)');
title('Small Steps & Deadband Check (+2° and +0.5°)');
xlim([0 1200]); ylim([-1 35]); legend('Location', 'southeast');