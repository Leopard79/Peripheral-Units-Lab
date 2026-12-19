%% ========================================================================
%  Falcon Eye - Pan Axis (28BYJ-48 Stepper) Simulink Builder & Validator
%  يبني نموذج pan_openloop.slx تلقائياً ويشغّله ويقارنه مع قياسات CSV
%% ========================================================================
clear; clc; close all;

%% 1. ثوابت النظام المقاسة (تُحمَّل تلقائياً إلى Base Workspace)
T_sim        = 2.2;          % زمن المحاكاة (s)
dt_step      = 0.001;        % خطوة الحل الثابتة ode4 (1 ms)
Ts_cam       = 0.033;         % زمن الإطار الفعلي للكاميرا (30 FPS)

v_max        = 80.0;         % أقصى سرعة زاوية للستيبر (deg/s)
a_max        = 120.0;        % أقصى تسارع زاوي للستيبر (deg/s^2)
K_x          = 18.73;        % الكسب الأفقي المقاس (px/deg)
R_x          = 0.68;         % تباين ضجيج قياس YOLO أفقياً (px^2)

Td_pan_val   = 0.040;        % التأخير الصافي المطابق لمنحنى plus10 (s)
Td_pan_nom   = 0.125;        % التأخير الاسمي المتحفظ لتصميم الحلقة المغلقة (s)

% معاملات المنطقة الخطية لغلاف الفرملة (تمنع التذبذب الرقمي قرب الصفر)
e_lin        = 0.05;         % نصف عرض المنطقة الخطية (deg)
k_lin        = sqrt(2 * a_max * e_lin) / e_lin;  % 69.282 (1/s)

% قيم التشغيل الافتراضية للنموذج
pan_step_deg = 10.0;
Td_pan       = Td_pan_val;

%% 2. إنشاء نموذج Simulink جديد ونظيف
modelName = 'pan_openloop';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist([modelName '.slx'], 'file') == 2
    delete([modelName '.slx']);
end

new_system(modelName);
open_system(modelName);

% ضبط إعدادات الحلّال
set_param(modelName, ...
    'SolverType',             'Fixed-step', ...
    'Solver',                 'ode4', ...
    'FixedStep',              'dt_step', ...
    'StopTime',               'T_sim', ...
    'ReturnWorkspaceOutputs', 'on');

%% 3. بناء الـ Subsystem الفيزيائي: Pan_Plant (يُستخدم لاحقاً في الحلقة المغلقة كما هو)
sub = [modelName '/Pan_Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', [710 120 840 230]);

% تفريغ محتوى الـ Subsystem الافتراضي
delete_line(sub, 'In1/1', 'Out1/1');
delete_block([sub '/In1']);
delete_block([sub '/Out1']);

% إضافة بلوكات Pan_Plant بالترتيب
add_block('simulink/Ports & Subsystems/In1', [sub '/w_cmd'], ...
    'Port', '1', 'Position', [30 113 60 127]);

add_block('simulink/Discontinuities/Saturation', [sub '/Saturation'], ...
    'UpperLimit', 'v_max', 'LowerLimit', '-v_max', ...
    'Position', [120 100 180 140]);

add_block('simulink/Discontinuities/Rate Limiter', [sub '/Rate_Limiter'], ...
    'RisingSlewLimit', 'a_max', 'FallingSlewLimit', '-a_max', ...
    'InitialCondition', '0', 'Position', [240 100 310 140]);

add_block('simulink/Continuous/Integrator', [sub '/Integrator'], ...
    'InitialCondition', '0', 'Position', [380 100 430 140]);

add_block('simulink/Math Operations/Gain', [sub '/Gain_Kx'], ...
    'Gain', 'K_x', 'Position', [510 100 570 140]);

add_block('simulink/Continuous/Transport Delay', [sub '/Transport_Delay'], ...
    'DelayTime', 'Td_pan', 'InitialOutput', '0', ...
    'Position', [640 100 700 140]);

add_block('simulink/Ports & Subsystems/Out1', [sub '/dx_px'], ...
    'Port', '1', 'Position', [770 113 800 127]);

add_block('simulink/Ports & Subsystems/Out1', [sub '/theta_cam'], ...
    'Port', '2', 'Position', [510 203 540 217]);

add_block('simulink/Ports & Subsystems/Out1', [sub '/w_act'], ...
    'Port', '3', 'Position', [380 203 410 217]);

% توصيل أسلاك Pan_Plant
add_line(sub, 'w_cmd/1',          'Saturation/1',      'autorouting', 'on');
add_line(sub, 'Saturation/1',     'Rate_Limiter/1',    'autorouting', 'on');
add_line(sub, 'Rate_Limiter/1',   'Integrator/1',      'autorouting', 'on');
add_line(sub, 'Rate_Limiter/1',   'w_act/1',           'autorouting', 'on');
add_line(sub, 'Integrator/1',     'Gain_Kx/1',         'autorouting', 'on');
add_line(sub, 'Integrator/1',     'theta_cam/1',       'autorouting', 'on');
add_line(sub, 'Gain_Kx/1',        'Transport_Delay/1', 'autorouting', 'on');
add_line(sub, 'Transport_Delay/1','dx_px/1',           'autorouting', 'on');

%% 4. بناء غلاف الفرملة المؤقت (لاختبار خطوة الموضع في الحلقة المفتوحة فقط)
add_block('simulink/Sources/Step', [modelName '/Step_Ref'], ...
    'Time', 'dt_step', 'Before', '0', 'After', 'pan_step_deg', 'SampleTime', '0', ...
    'Position', [40 155 80 185]);

add_block('simulink/Math Operations/Sum', [modelName '/Sum_Err'], ...
    'IconShape', 'round', 'Inputs', '|+-', ...
    'Position', [135 160 165 190]);

add_block('simulink/Math Operations/Sign', [modelName '/Sign_e'], ...
    'Position', [225 60 265 90]);

add_block('simulink/Math Operations/Abs', [modelName '/Abs_e'], ...
    'Position', [225 155 265 185]);

add_block('simulink/Math Operations/Gain', [modelName '/Gain_2a'], ...
    'Gain', '2*a_max', 'Position', [325 115 385 145]);

add_block('simulink/Math Operations/Sqrt', [modelName '/Sqrt_2ae'], ...
    'Position', [425 115 465 145]);

add_block('simulink/Math Operations/Product', [modelName '/Prod_Brk'], ...
    'Inputs', '**', 'Position', [515 95 550 135]);

add_block('simulink/Math Operations/Gain', [modelName '/Gain_klin'], ...
    'Gain', 'k_lin', 'Position', [325 230 385 260]);

add_block('simulink/Signal Routing/Switch', [modelName '/Switch_Lin'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', 'e_lin', ...
    'Position', [605 145 650 205]);

%% 5. مسار الرؤية الواقعي (30 FPS + ضجيج YOLO) ومخارج التسجيل والعرض
add_block('simulink/Sinks/To Workspace', [modelName '/ToWS_dx'], ...
    'VariableName', 'y_pan_sim', 'SaveFormat', 'Timeseries', ...
    'Position', [920 60 1005 85]);

add_block('simulink/Discrete/Zero-Order Hold', [modelName '/ZOH_30FPS'], ...
    'SampleTime', 'Ts_cam', 'Position', [920 125 975 155]);

add_block('simulink/Sources/Random Number', [modelName '/YOLO_Noise'], ...
    'Mean', '0', 'Variance', 'R_x', 'Seed', '42', 'SampleTime', 'Ts_cam', ...
    'Position', [920 190 975 220]);

add_block('simulink/Math Operations/Sum', [modelName '/Sum_Noise'], ...
    'IconShape', 'round', 'Inputs', '|++', ...
    'Position', [1025 130 1055 160]);

add_block('simulink/Sinks/To Workspace', [modelName '/ToWS_noisy'], ...
    'VariableName', 'y_pan_noisy', 'SaveFormat', 'Timeseries', ...
    'Position', [1110 190 1205 215]);

add_block('simulink/Signal Routing/Mux', [modelName '/Mux_DX'], ...
    'Inputs', '2', 'Position', [1120 85 1130 145]);

add_block('simulink/Sinks/Scope', [modelName '/Scope_DeltaX'], ...
    'Position', [1180 100 1220 130]);

add_block('simulink/Sinks/To Workspace', [modelName '/ToWS_theta'], ...
    'VariableName', 'theta_cam_sim', 'SaveFormat', 'Timeseries', ...
    'Position', [920 260 1015 285]);

add_block('simulink/Sinks/Scope', [modelName '/Scope_Theta'], ...
    'Position', [1060 260 1100 285]);

add_block('simulink/Sinks/To Workspace', [modelName '/ToWS_omega'], ...
    'VariableName', 'w_act_sim', 'SaveFormat', 'Timeseries', ...
    'Position', [920 320 1015 345]);

add_block('simulink/Sinks/Scope', [modelName '/Scope_Omega'], ...
    'Position', [1060 320 1100 345]);

%% 6. توصيل الأسلاك في النموذج الرئيسي
% غلاف الفرملة -> Pan_Plant
add_line(modelName, 'Step_Ref/1',   'Sum_Err/1',    'autorouting', 'on');
add_line(modelName, 'Sum_Err/1',    'Sign_e/1',     'autorouting', 'on');
add_line(modelName, 'Sum_Err/1',    'Abs_e/1',      'autorouting', 'on');
add_line(modelName, 'Sum_Err/1',    'Gain_klin/1',  'autorouting', 'on');
add_line(modelName, 'Abs_e/1',      'Gain_2a/1',    'autorouting', 'on');
add_line(modelName, 'Gain_2a/1',    'Sqrt_2ae/1',   'autorouting', 'on');
add_line(modelName, 'Sign_e/1',     'Prod_Brk/1',   'autorouting', 'on');
add_line(modelName, 'Sqrt_2ae/1',   'Prod_Brk/2',   'autorouting', 'on');
add_line(modelName, 'Prod_Brk/1',   'Switch_Lin/1', 'autorouting', 'on');
add_line(modelName, 'Abs_e/1',      'Switch_Lin/2', 'autorouting', 'on');
add_line(modelName, 'Gain_klin/1',  'Switch_Lin/3', 'autorouting', 'on');
add_line(modelName, 'Switch_Lin/1', 'Pan_Plant/1',  'autorouting', 'on');

% التغذية الراجعة لزاوية الكاميرا (تُحذف عند الانتقال للحلقة المغلقة)
add_line(modelName, 'Pan_Plant/2',  'Sum_Err/2',    'autorouting', 'on');

% مخارج Pan_Plant إلى الرؤية والـ Workspace والـ Scopes
add_line(modelName, 'Pan_Plant/1',  'ToWS_dx/1',      'autorouting', 'on');
add_line(modelName, 'Pan_Plant/1',  'ZOH_30FPS/1',    'autorouting', 'on');
add_line(modelName, 'Pan_Plant/1',  'Mux_DX/1',       'autorouting', 'on');
add_line(modelName, 'ZOH_30FPS/1',  'Sum_Noise/1',    'autorouting', 'on');
add_line(modelName, 'YOLO_Noise/1', 'Sum_Noise/2',    'autorouting', 'on');
add_line(modelName, 'Sum_Noise/1',  'ToWS_noisy/1',   'autorouting', 'on');
add_line(modelName, 'Sum_Noise/1',  'Mux_DX/2',       'autorouting', 'on');
add_line(modelName, 'Mux_DX/1',     'Scope_DeltaX/1', 'autorouting', 'on');

add_line(modelName, 'Pan_Plant/2',  'ToWS_theta/1',   'autorouting', 'on');
add_line(modelName, 'Pan_Plant/2',  'Scope_Theta/1',  'autorouting', 'on');
add_line(modelName, 'Pan_Plant/3',  'ToWS_omega/1',   'autorouting', 'on');
add_line(modelName, 'Pan_Plant/3',  'Scope_Omega/1',  'autorouting', 'on');

% حفظ النموذج
save_system(modelName);
fprintf('تم بناء وحفظ النموذج بنجاح: %s.slx\n\n', modelName);

%% 7. تشغيل اختبارات التحقق تلقائياً ومقارنتها مع البيانات الحقيقية
% الاختبار 1: خطوة 10° عند Td = 40 ms (التحقق الديناميكي)
pan_step_deg = 10.0; Td_pan = Td_pan_val;
out_val = sim(modelName);
dx_val  = out_val.get('y_pan_sim');
dx_nsy  = out_val.get('y_pan_noisy');
w_10    = out_val.get('w_act_sim');

% الاختبار 2: خطوة 10° عند Td = 125 ms (أسوأ حالة اسمية للتصميم)
pan_step_deg = 10.0; Td_pan = Td_pan_nom;
out_nom = sim(modelName);
dx_nom  = out_nom.get('y_pan_sim');

% الاختبار 3: خطوة 15° عند Td = 125 ms (فحص زمن الالتقاط <= 1.0 s)
pan_step_deg = 15.0; Td_pan = Td_pan_nom;
out_15  = sim(modelName);
dx_15   = out_15.get('y_pan_sim');
w_15    = out_15.get('w_act_sim');

% الاختبار 4: خطوة 60° عند Td = 125 ms (فحص تشبّع السرعة 80 deg/s)
pan_step_deg = 60.0; Td_pan = Td_pan_nom;
out_60  = sim(modelName);
dx_60   = out_60.get('y_pan_sim');
w_60    = out_60.get('w_act_sim');

% إعادة القيم الافتراضية في Workspace ليصبح النموذج جاهزاً للتشغيل اليدوي عند 10°
pan_step_deg = 10.0; Td_pan = Td_pan_val;

%% 8. طباعة جدول ملخص الاختبارات وحساب RMSE
calc_ts = @(ts_obj, target_px) ts_obj.Time(find(abs(ts_obj.Data - target_px) > 0.02*target_px, 1, 'last'));

fprintf('==================== ملخص نتائج محاكاة Pan ====================\n');
fprintf('10 deg @ Td=40ms  | v_peak = %5.2f deg/s | Ts(2%%) = %6.1f ms | Final = %.1f px\n', ...
    max(w_10.Data), calc_ts(dx_val, 10*K_x)*1000, dx_val.Data(end));
fprintf('10 deg @ Td=125ms | v_peak = %5.2f deg/s | Ts(2%%) = %6.1f ms | Final = %.1f px\n', ...
    max(w_10.Data), calc_ts(dx_nom, 10*K_x)*1000, dx_nom.Data(end));
fprintf('15 deg @ Td=125ms | v_peak = %5.2f deg/s | Ts(2%%) = %6.1f ms | Final = %.1f px\n', ...
    max(w_15.Data), calc_ts(dx_15,  15*K_x)*1000, dx_15.Data(end));
fprintf('60 deg @ Td=125ms | v_peak = %5.2f deg/s | Ts(2%%) = %6.1f ms | Final = %.1f px\n', ...
    max(w_60.Data), calc_ts(dx_60,  60*K_x)*1000, dx_60.Data(end));

has_p10 = (exist('step_response_plus10.csv', 'file') == 2);
has_r0  = (exist('step_response_return0.csv', 'file') == 2);

if has_p10
    p10 = readtable('step_response_plus10.csv');
    rmse_p10_v = sqrt(mean((abs(p10.delta_x_px) - interp1(dx_val.Time, dx_val.Data, p10.time_sec, 'linear', 0)).^2));
    rmse_p10_n = sqrt(mean((abs(p10.delta_x_px) - interp1(dx_nom.Time, dx_nom.Data, p10.time_sec, 'linear', 0)).^2));
    fprintf('---------------------------------------------------------------\n');
    fprintf('RMSE vs plus10.csv  | Td=40ms: %.2f px (%.2f%%) | Td=125ms: %.2f px\n', ...
        rmse_p10_v, 100*rmse_p10_v/(10*K_x), rmse_p10_n);
end
if has_r0
    pr0 = readtable('step_response_return0.csv');
    rmse_r0_v = sqrt(mean((abs(pr0.delta_x_px) - interp1(dx_val.Time, dx_val.Data, pr0.time_sec, 'linear', 0)).^2));
    fprintf('RMSE vs return0.csv | Td=40ms: %.2f px (%.2f%%)\n', ...
        rmse_r0_v, 100*rmse_r0_v/(10*K_x));
end
fprintf('===============================================================\n');

%% 9. رسم نتائج التحقق وملفات السرعة
figure('Name', 'Falcon Eye - Pan Simulink Validation', 'Position', [80 100 1180 460]);

% اللوحة اليسرى: مقارنة الإزاحة بالبكسل مع البيانات الحقيقية
subplot(1, 2, 1); hold on; grid on;
if has_p10
    plot(p10.time_sec*1000, abs(p10.delta_x_px), 'bo', 'MarkerSize', 5, 'DisplayName', 'Measured: plus10.csv');
end
if has_r0
    plot(pr0.time_sec*1000, abs(pr0.delta_x_px), 'gs', 'MarkerSize', 4.5, 'DisplayName', 'Measured: return0.csv');
end
plot(dx_val.Time*1000, dx_val.Data, 'r-',  'LineWidth', 2.2, 'DisplayName', 'Simulink Clean (Td = 40 ms)');
plot(dx_nsy.Time*1000, dx_nsy.Data, 'm:',  'LineWidth', 1.2, 'DisplayName', 'Simulink 30FPS + YOLO Noise');
plot(dx_nom.Time*1000, dx_nom.Data, '--',  'Color', [0.9 0.45 0], 'LineWidth', 1.8, 'DisplayName', 'Simulink Design (Td = 125 ms)');
xlim([0 1000]); ylim([-5 205]);
xlabel('Time (ms)'); ylabel('|\Delta X| (px)');
title('Pan Step Response (+10^\circ) — Open-Loop Validation');
legend('Location', 'southeast');

% اللوحة اليمنى: ملف السرعة (المثلثي عند 10° و15° مقابل شبه المنحرف المشبّع عند 60°)
subplot(1, 2, 2); hold on; grid on;
plot(w_10.Time*1000, w_10.Data, 'b-',  'LineWidth', 2.0, 'DisplayName', '10^\circ Step (Triangular, peak 34.7^\circ/s)');
plot(w_15.Time*1000, w_15.Data, 'g-',  'LineWidth', 2.0, 'DisplayName', '15^\circ Step (Triangular, peak 42.5^\circ/s)');
plot(w_60.Time*1000, w_60.Data, 'r-',  'LineWidth', 2.0, 'DisplayName', '60^\circ Step (Trapezoidal, sat 80.0^\circ/s)');
yline(v_max, 'k--', 'LineWidth', 1.2, 'DisplayName', 'v_{max} = 80^\circ/s');
xlim([0 1600]); ylim([-5 90]);
xlabel('Time (ms)'); ylabel('Angular Velocity \omega (deg/s)');
title('Stepper Speed & Acceleration Saturation Verification');
legend('Location', 'northeast');