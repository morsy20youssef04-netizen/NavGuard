function plot_stage1(log)
% PLOT_STAGE1  Mission and vehicle figures for the Stage 1 baseline flight.

r2d   = 180/pi;
cfg   = log.cfg;
MODE  = ng_mission_modes();
wps   = cfg.mission.waypoints;
is_lo = log.mode == MODE.LOITER;

figure('Name', 'NavGuard Stage 1 - Mission', 'Color', 'w');

subplot(2, 2, [1 3]);
plot(log.east(~is_lo), log.north(~is_lo), 'b-', 'LineWidth', 1.6); hold on;
plot(log.east(is_lo), log.north(is_lo), '-', 'Color', [0.85 0.45 0.05], 'LineWidth', 1.4);
plot(wps(:,2), wps(:,1), 'ks', 'MarkerSize', 8, 'MarkerFaceColor', [0.9 0.9 0.9]);
plot(cfg.mission.home(2), cfg.mission.home(1), 'g^', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
for i = 1:size(wps,1)
    text(wps(i,2)+60, wps(i,1), sprintf('WP%d', i));
end
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)'); title('Ground track');
legend({'Legs', 'Loiter', 'Waypoints', 'Home'}, 'Location', 'best');

subplot(2, 2, 2);
plot(log.t, log.h_cmd, 'r--', 'LineWidth', 1.2); hold on;
plot(log.t, log.alt, 'b-', 'LineWidth', 1.4); grid on;
xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude tracking');
legend({'Command', 'Actual'}, 'Location', 'best');

subplot(2, 2, 4);
te = log.track_err;  te(is_lo) = NaN;
plot(log.t, te, 'b-', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('Cross-track (m)'); title('Cross-track error on legs');

figure('Name', 'NavGuard Stage 1 - Vehicle and IMU', 'Color', 'w');

subplot(2, 2, 1);
plot(log.t, log.phi_cmd*r2d, 'r--', 'LineWidth', 1.0); hold on;
plot(log.t, log.phi*r2d, 'b-', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('\phi (deg)'); title('Bank angle');
legend({'Command', 'Actual'}, 'Location', 'best');

subplot(2, 2, 2);
plot(log.t, log.gam*r2d, 'b-', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('\gamma (deg)'); title('Flight path angle');

subplot(2, 2, 3);
plot(log.t, log.omega_b(1,:)*r2d, 'LineWidth', 1.0); hold on;
plot(log.t, log.omega_b(2,:)*r2d, 'LineWidth', 1.0);
plot(log.t, log.omega_b(3,:)*r2d, 'LineWidth', 1.0); grid on;
xlabel('Time (s)'); ylabel('deg/s'); title('Body rates (gyro truth)');
legend({'p', 'q', 'r'}, 'Location', 'best');

subplot(2, 2, 4);
plot(log.t, sqrt(sum(log.f_b.^2, 1)) / cfg.env.g, 'b-', 'LineWidth', 1.2); hold on;
plot(log.t, ones(size(log.t)), 'k:'); grid on;
xlabel('Time (s)'); ylabel('|f| / g'); title('Load factor');

end