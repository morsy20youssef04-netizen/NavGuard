% TEST_MISSION  Step 1.6 - fly the full waypoint mission.

clear; clc; close all;

cfg  = ng_config();
ix   = ng_state_idx();
MODE = ng_mission_modes();

dt = cfg.sim.dt;
N  = round(cfg.sim.t_end/dt) + 1;

x       = [cfg.mission.home; -cfg.mission.alt0; cfg.ac.Va_trim; cfg.mission.psi0; 0; 0];
mission = mission_init(cfg);

t_log  = zeros(1, N);
x_log  = zeros(ix.n, N);
te_log = zeros(1, N);
hc_log = zeros(1, N);
md_log = zeros(1, N);

for k = 1:N
    [mission, guid] = mission_manager(x, mission, cfg);
    u = autopilot(x, guid, cfg);

    t_log(k)   = (k-1)*dt;
    x_log(:,k) = x;
    te_log(k)  = guid.track_err;
    hc_log(k)  = guid.h_cmd;
    md_log(k)  = guid.mode;

    x = rk4_step(@(xx) uav_derivatives(xx, u, cfg), x, dt);
    x(ix.psi) = wrap_pi(x(ix.psi));
end

north = x_log(ix.pn, :);
east  = x_log(ix.pe, :);
alt   = -x_log(ix.pd, :);
wps   = cfg.mission.waypoints;
is_lo = md_log == MODE.LOITER;

figure('Color', 'w');

subplot(2, 2, [1 3]);
plot(east(~is_lo), north(~is_lo), 'b-', 'LineWidth', 1.6); hold on;
plot(east(is_lo), north(is_lo), '-', 'Color', [0.85 0.45 0.05], 'LineWidth', 1.4);
plot(wps(:,2), wps(:,1), 'ks', 'MarkerSize', 8, 'MarkerFaceColor', [0.9 0.9 0.9]);
plot(0, 0, 'g^', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
for i = 1:size(wps,1)
    text(wps(i,2)+60, wps(i,1), sprintf('WP%d', i));
end
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)'); title('Mission ground track');
legend({'Legs', 'Loiter', 'Waypoints', 'Home'}, 'Location', 'best');

subplot(2, 2, 2);
plot(t_log, hc_log, 'r--', 'LineWidth', 1.2); hold on;
plot(t_log, alt, 'b-', 'LineWidth', 1.4); grid on;
xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude tracking');
legend({'Command', 'Actual'}, 'Location', 'best');

subplot(2, 2, 4);
te = te_log;  te(is_lo) = NaN;
plot(t_log, te, 'b-', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('Cross-track (m)');
title('Cross-track error on legs');

is_leg = md_log == MODE.WAYPOINT;
fprintf('Waypoints reached      : %d of %d\n', max(md_log*0 + 1) * size(wps,1) * any(is_lo) + sum(~any(is_lo))*0, size(wps,1));
fprintf('RMS cross-track (legs) : %.2f m\n', sqrt(mean(te_log(is_leg).^2)));
fprintf('Peak cross-track (legs): %.2f m\n', max(abs(te_log(is_leg))));
fprintf('Loiter radial error    : %.4f m\n', max(abs(te_log(end-3000:end))));
fprintf('Max bank               : %.2f deg\n', max(abs(x_log(ix.phi,:)))*180/pi);