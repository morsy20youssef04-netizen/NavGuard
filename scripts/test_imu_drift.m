% TEST_IMU_DRIFT  Step 3.1 - how fast does an unaided IMU drift?
%
% The aircraft sits perfectly level and stationary. Integrate the corrupted
% IMU output and watch position error grow. This is the number that decides
% how long the aircraft can survive after rejecting GPS in Stage 5.

clear; clc; close all;

cfg = ng_config();
rng(7);

g  = cfg.env.g;
dt = 1/cfg.imu.rate;

imu_err = imu_init(cfg);

imu_true.omega_b = [0; 0; 0];
imu_true.f_b     = [0; 0; -g];

T = 120;
N = round(T/dt);

v = [0;0;0];  p = [0;0;0];
t_log = zeros(1,N);  p_log = zeros(1,N);

for k = 1:N
    [imu_meas, imu_err] = imu_error_model(imu_true, imu_err, cfg);

    % Level and stationary, so body axes align with NED. Add gravity back
    % to turn specific force into inertial acceleration.
    a = imu_meas.f_b + [0; 0; g];

    v = v + a*dt;
    p = p + v*dt;

    t_log(k) = k*dt;
    p_log(k) = norm(p(1:2));
end

b = norm(imu_err.b_a0(1:2));

figure('Color','w');
plot(t_log, p_log, 'b-', 'LineWidth', 1.5); hold on;
plot(t_log, 0.5*b*t_log.^2, 'r--', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('Horizontal position error (m)');
title('Free-inertial drift');
legend({'Simulated', '0.5 b t^2 (theory)'}, 'Location', 'northwest');

fprintf('Accelerometer bias (horizontal): %.4e m/s^2\n\n', b);
for tc = [10 30 60 120]
    k = round(tc/dt);
    fprintf('  t = %3d s : error %8.2f m   (theory %8.2f m)\n', ...
        tc, p_log(k), 0.5*b*tc^2);
end