% TEST_EKF_INIT  Step 3.5 - state definition and covariance structure.

clear; clc;

cfg = ng_config();
ie  = ekf_state_idx();
d2r = pi/180;
g   = cfg.env.g;

R0  = euler_to_dcm(0, 0, 0);
ekf = ekf_init([0;0;-100], [20;0;0], R0, cfg);

sd = sqrt(diag(ekf.P));

fprintf('INITIAL UNCERTAINTY (1-sigma)\n');
fprintf('  position : %8.3f m\n',        sd(ie.dp(1)));
fprintf('  velocity : %8.3f m/s\n',      sd(ie.dv(1)));
fprintf('  attitude : %8.3f deg\n',      sd(ie.dth(1))/d2r);
fprintf('  accel b  : %8.4f m/s^2 (%.1f mg)\n', sd(ie.ba(1)), sd(ie.ba(1))/g*1000);
fprintf('  gyro b   : %8.3e rad/s (%.1f deg/h)\n', sd(ie.bg(1)), sd(ie.bg(1))/d2r*3600);

fprintf('\nSTRUCTURAL CHECKS\n');
fprintf('  P symmetric            : %d\n', isequal(ekf.P, ekf.P.'));
fprintf('  P positive definite    : %d  (min eig %.3e)\n', all(eig(ekf.P) > 0), min(eig(ekf.P)));
fprintf('  Q positive semidefinite: %d\n', all(eig(ekf.Q) >= -1e-20));
fprintf('  Q zero on position rows: %d\n', all(all(ekf.Q(ie.dp,:) == 0)));

figure('Color','w');
imagesc(log10(abs(ekf.P) + 1e-20));
colorbar; axis square;
title('log_{10}|P_0|  -  block diagonal at initialisation');
xlabel('state'); ylabel('state');
set(gca, 'XTick', [2 5 8 11 14], 'XTickLabel', {'dp','dv','d\theta','b_a','b_g'});
set(gca, 'YTick', [2 5 8 11 14], 'YTickLabel', {'dp','dv','d\theta','b_a','b_g'});