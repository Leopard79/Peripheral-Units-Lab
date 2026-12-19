% data = readtable('step_response_plus10.csv'); plot(data.time_sec, data.delta_x_px);
%  figure;
% back = readtable('step_response_return0.csv');plot(back.time_sec,back.delta_x_px);

% tiltData = readtable('tilt_step_step0_5deg.csv');

% x_steady = data.cx_px(data.time_sec >= 1.0);
% 
% mean_x = mean(x_steady);
% var_x = var(x_steady);
% sigma_x = std(x_steady)



%% Falcon Eye - Pan Axis Parameters (Measured Data)
clear; clc;

% إعدادات المحاكاة والكاميرا
T_sim   = 2.2;      % زمن المحاكاة (يطابق مدة تسجيل ملفات CSV)
dt_step = 0.001;    % خطوة الحل الثابتة (1 ms)
Ts_cam  = 1/30;     % زمن الإطار الفعلي عند 30 FPS

% ثوابت محور Pan المقاسة
v_max      = 80.0;   % أقصى سرعة زاوية (deg/s)
a_max      = 120.0;  % أقصى تسارع زاوي (deg/s^2)
K_x        = 18.73;  % الكسب الأفقي (px/deg)
Td_pan_val = 0.040;  % تأخير خط الأنابيب المطابق لمنحنى plus10 (s)
Td_pan_nom = 0.125;  % التأخير الاسمي المتحفظ لتصميم الحلقة المغلقة (s)
R_x        = 0.68;   % تباين ضجيج قياس YOLO أفقياً (px^2)

% معاملات غلاف الفرملة (لتحويل خطأ الزاوية إلى سرعة مرجعية)
gain_2a = 2 * a_max;                            % 240
e_lin   = 0.05;                                 % نصف عرض المنطقة الخطية الاختيارية (deg)
k_lin   = sqrt(2 * a_max * e_lin) / e_lin;      % 69.282 (1/s)

% ضجيج YOLO لبلوك Band-Limited White Noise (Noise power = R_x * Ts_cam)
noise_pwr_x = R_x * Ts_cam;                     % ~0.02267

% إشارة الاختبار
pan_step_deg = 10.0;
x_base_p10   = 292.29;  % نقطة البداية في ملف plus10.csv (للمطابقة بالإحداثيات الخام إن رغبت)

% قيمة التأخير الفعّالة حالياً في Simulink (بدّلها إلى Td_pan_nom للمقارنة)
Td_pan = Td_pan_val;
backlash_deg = 0.5;     % الحد الأعلى للفضاوة المقاسة (للبلوك الاختياري فقط)