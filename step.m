data = readtable('step_response_plus10.csv'); %plot(data.time_sec, data.delta_x_px);
% figure;
% back = readtable('step_response_return0.csv');plot(back.time_sec,back.delta_x_px);

% tiltData = readtable('tilt_step_step0_5deg.csv');

x_steady = data.cx_px(data.time_sec >= 1.0);

mean_x = mean(x_steady);
var_x = var(x_steady);
sigma_x = std(x_steady);
