% TEST_EKF_PREDICT  Step 3.6 - mechanization and covariance propagation.
%
% Feeds the perfect Stage 1 IMU into the mechanization. Errors here are
% pure mechanization error, with no sensor error involved.

clear; clc; close all;

cfg = ng_config();
cfg.sim.t_end = 120;

ix  = ng_state_idx();
log = run_navguard(cfg);

truth_p = @(k) [log.north(k); log.east(k); log.x(ix.pd,k)];
truth_v = @(k) [log.Va(k)*cos(log.gam(k))*cos(log.psi(k)); ...
    log.Va(k)*cos(log.gam(k))*sin(log.psi(k)); ...
    -log.Va(k)*sin(log.gam(k))];
truth_R = @(k) euler_to_dcm(log.phi(k), log.gam(k), log.psi(k));

ekf = ekf_init(truth_p(1), truth_v(1), truth_R(1), cfg);

N  = numel(log.t);
EP = zeros(1,N-1);  EA = zeros(1,N-1);
SP = zeros(1,N-1);

for k = 1:N-1
    imu.f_b     = log.f_b(:,k);
    imu.omega_b = log.omega_b(:,k);

    ekf = ekf_predict(ekf, imu, cfg);

    EP(k) = norm(ekf.p - truth_p(k+1));
    dR    = truth_R(k+1) * ekf.R_n2b.';
    EA(k) = acos(min(1, max(-1, (trace(dR)-1)/2)));
    SP(k) = sqrt(ekf.P(1,1));
end

t = log.t(2:end);

fprintf('MECHANIZATION with a perfect IMU\n');
for tc = [20 40 60 120]
    k = round(tc/cfg.sim.dt);
    fprintf('  t = %3d s : position %8.3f m,  attitude %.3e deg\n', ...
        tc, EP(k), EA(k)*180/pi);
end

fprintf('\nSTRUCTURAL CHECKS\n');
fprintf('  DCM orthonormal      : %.3e\n', max(max(abs(ekf.R_n2b*ekf.R_n2b.' - eye(3)))));
fprintf('  P symmetric          : %d\n', norm(ekf.P - ekf.P.') < 1e-18);
fprintf('  P positive definite  : %d\n', all(eig(ekf.P) > 0));
fprintf('  position 1-sigma grew: %.2f m -> %.2f m\n', SP(1), SP(end));

figure('Color','w');
subplot(1,3,1);
plot(t, EP, 'b-', 'LineWidth', 1.3); grid on;
xlabel('Time (s)'); ylabel('m'); title('Position error');

subplot(1,3,2);
plot(t, EA*180/pi, 'r-', 'LineWidth', 1.3); hold on;
plot(t, abs(log.phi(2:end))*180/pi/100, 'k:', 'LineWidth', 1);
grid on;
xlabel('Time (s)'); ylabel('deg'); title('Attitude error (bank/100 dotted)');

subplot(1,3,3);
semilogy(t, SP, 'b-', 'LineWidth', 1.3); grid on;
xlabel('Time (s)'); ylabel('m'); title('Filter position 1-\sigma');