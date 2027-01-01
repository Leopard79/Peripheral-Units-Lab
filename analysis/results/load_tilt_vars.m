%% load_tilt_vars.m
% تحميل معاملات محور Tilt (سيرفو MG90S) وبيانات التجارب العملية إلى Workspace
% بدون تعديل أو إعادة كتابة ملف tilt_openloop.slx

% --- 1. معاملات النموذج الديناميكي المقاسة (FOPDT) ---
K_y            = 16.65;     % الكسب العمودي المقاس (px/deg) -> VFOV ~ 28.8 deg
Td_tilt        = 0.111;     % التأخير الصافي المقاس (s) (USB + YOLO + Servo)
tau_tilt       = 0.030;     % الثابت الزمني لسيرفو MG90S مع حمل الكاميرا (s)

% --- 2. الحدود الفيزيائية واللاخطية للـ MG90S ---
theta_min_tilt = -45.0;     % أدنى إزاحة زاوية آمنة حول المنتصف 90° (deg)
theta_max_tilt =  45.0;     % أقصى إزاحة زاوية آمنة حول المنتصف 90° (deg)
w_max_tilt     = 350.0;     % أقصى سرعة زاوية للسيرفو تحت الحمل (deg/s)

% خلوص التروس والمنطقة الميتة (Deadband/Backlash):
% عرض 1.2° (نصف عرض ±0.6°) يفسّر: خطوة 0.5° -> 0° وخطوة 2.0° -> 1.4° (~23 px)
% ملاحظة: أبقِ USE_BACKLASH = 0 أثناء Model Linearizer / PID Tuner،
% وغيّره إلى 1 عند اختبار أثر المنطقة الميتة والخطوات الصغيرة.
backlash_deg   = 1.2;       % (deg)
USE_BACKLASH   = 0;         % 0 = خطي (مناسب للـ PID Tuner) | 1 = تفعيل Backlash

% --- 3. ضجيج YOLO وزمن الكاميرا وإعدادات المحاكاة ---
R_y            = 0.35;      % تباين ضجيج YOLO العمودي المجمّع (px^2) -> std ~ 0.59 px
Ts_cam         = 0.033;     % زمن إطار الكاميرا المقاس (~30 FPS)
step_deg_test  = 10.0;      % خطوة الاختبار الافتراضية في الحلقة المفتوحة (deg)
t_sim_end      = 1.25;      % زمن المحاكاة (s) لمطابقة ملفات التجارب

% --- 4. تحميل ملفات CSV العملية إن وجدت في نفس المجلد ---
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    scriptDir = pwd;
end

csvFiles = {
    'exp_plus10',   'tilt_step_plus10.csv';
    'exp_return0',  'tilt_step_return0.csv';
    'exp_step2',    'tilt_step_step2deg.csv';
    'exp_step1',    'tilt_step_step1deg.csv';
    'exp_step0_5',  'tilt_step_step0_5deg.csv'
};

for k = 1:size(csvFiles, 1)
    fpath = fullfile(scriptDir, csvFiles{k, 2});
    if isfile(fpath)
        assignin('base', csvFiles{k, 1}, readtable(fpath));
    end
end

fprintf('[load_tilt_vars] تم تحميل معاملات MG90S: Ky=%.2f px/deg, Td=%.3fs, tau=%.3fs, Ry=%.2f px^2, USE_BACKLASH=%d\n', ...
    K_y, Td_tilt, tau_tilt, R_y, USE_BACKLASH);