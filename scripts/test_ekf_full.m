% TEST_EKF_FULL  Step 3.7 - the complete INS/GNSS filter.
%
% Corrupted IMU at 100 Hz, GPS fixes at 5 Hz. Compare against the unaided
% drift from Step 3.6, and check the filter is statistically consistent.

clear; clc; close all;

cfg = ng_config();
cfg.sim.t_end = 300;
rng(31);

ix  = ng_state_idx();
ie  = ekf_state_idx();
log = run_navguard(cfg);

tp = @(k) [log.north(k); log.east(k); log.x(ix.pd,k)];
tv = @(k) [log.Va(k)*cos(log.gam(k))*cos(log.psi(k)); ...
           log.Va(k)*cos(log.gam(k))*sin(log.psi(k)); ...
          -log.Va(k)*sin(log.gam(k))];
tR = @(k) euler_to_dcm(log.phi(k), log.gam(k), log.psi(k));

imu_err = imu_init(cfg);
gnss    = gnss_init(cfg);

% Start with a deliberate 5 m position error, so convergence is visible.
ekf = ekf_init(tp(1) + [5;-3;2], tv(1), tR(1), cfg);

N     = numel(log.t);
gstep = round((1/cfg.gnss.rate) / cfg.sim.dt);

EP = zeros(1,N);  SP = zeros(1,N);
BA = zeros(3,N);  BG = zeros(3,N);
NIS = [];  TN = [];

for k = 1:N
    imu_true.f_b     = log.f_b(:,k);
    imu_true.omega_b = log.omega_b(:,k);
    [imu_meas, imu_err] = imu_error_model(imu_true, imu_err, cfg);

    ekf = ekf_predict(ekf, imu_meas, cfg);

    if mod(k-1, gstep) == 0
        [m, gnss] = gnss_measure(tp(k), gnss, cfg);
        fix = gnss_leastsq(m, [ekf.p; 0], cfg);

        if fix.ok
            sr = mean(m.sigma);
            R_meas = diag([ (fix.dop.HDOP*sr)^2/2, ...
                            (fix.dop.HDOP*sr)^2/2, ...
                            (fix.dop.VDOP*sr)^2 ]);
            [ekf, innov] = ekf_update(ekf, fix.p, R_meas, cfg);
            NIS(end+1) = innov.nis;
            TN(end+1)  = log.t(k);
        end
    end

    EP(k)   = norm(ekf.p - tp(k));
    SP(k)   = sqrt(trace(ekf.P(ie.dp, ie.dp)));
    BA(:,k) = ekf.b_a;
    BG(:,k) = ekf.b_g;
end

fprintf('AIDED NAVIGATION, %.0f s\n', log.t(end));
fprintf('  position error: RMS %.2f m, final %.2f m, max %.2f m\n', ...
        sqrt(mean(EP.^2)), EP(end), max(EP));

fprintf('\nBIAS ESTIMATION (learned from position measurements alone)\n');
fprintf('  accel true : [%7.4f %7.4f %7.4f] m/s^2\n', imu_err.b_a0);
fprintf('  accel est  : [%7.4f %7.4f %7.4f]\n', BA(:,end));
fprintf('  gyro true  : [%9.2e %9.2e %9.2e] rad/s\n', imu_err.b_g0);
fprintf('  gyro est   : [%9.2e %9.2e %9.2e]\n', BG(:,end));

fprintf('\nNIS CONSISTENCY (chi-square, 3 dof)\n');
fprintf('  mean %.3f (expect 3), variance %.3f (expect 6)\n', mean(NIS), var(NIS));
fprintf('  above the 95%% gate: %.1f%% (expect 5%%)\n', 100*mean(NIS > 7.815));

figure('Color','w');

subplot(2,2,1);
plot(log.t, EP, 'b-', 'LineWidth', 1.2); hold on;
plot(log.t, SP, 'r--', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('m'); title('Position error vs filter 1-\sigma');
legend({'actual error', 'filter 1-\sigma'});

subplot(2,2,2);
plot(TN, NIS, 'b.', 'MarkerSize', 4); hold on;
plot([TN(1) TN(end)], [3 3], 'g-', 'LineWidth', 1.5);
plot([TN(1) TN(end)], [7.815 7.815], 'r--', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('NIS'); title('Innovation consistency');
legend({'NIS', 'expected mean', '95% gate'});

subplot(2,2,3);
plot(log.t, BA.', 'LineWidth', 1.1); hold on;
for i = 1:3
    plot([0 log.t(end)], [imu_err.b_a0(i) imu_err.b_a0(i)], 'k:');
end
grid on; xlabel('Time (s)'); ylabel('m/s^2'); title('Accel bias (dotted = true)');

subplot(2,2,4);
plot(log.t, BG.'*180/pi*3600, 'LineWidth', 1.1); hold on;
for i = 1:3
    plot([0 log.t(end)], [1 1]*imu_err.b_g0(i)*180/pi*3600, 'k:');
end
grid on; xlabel('Time (s)'); ylabel('deg/h'); title('Gyro bias (dotted = true)');