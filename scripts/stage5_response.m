% STAGE5_RESPONSE  Steps 5.9-5.11 - with and without the integrity response.

clear; clc; close all;

cfg = ng_config();
cfg.sim.t_end   = 300;
cfg.attack.type = 'spoof';

rng(5);  cfg.resp.enable = false;  Lno = run_navguard_nav(cfg);
rng(5);  cfg.resp.enable = true;   Lyes = run_navguard_nav(cfg);

dn = sqrt(Lno.north.^2  + Lno.east.^2);
dy = sqrt(Lyes.north.^2 + Lyes.east.^2);
ka = find(Lyes.alarm, 1);

fprintf('Detection at t = %.1f s (%.1f s after onset), nav error %.1f m\n', ...
    Lyes.t(ka), Lyes.t(ka) - cfg.attack.t_start, Lyes.nav_err(ka));

fprintf('\nAt t = %.0f s:      no response    with response\n', cfg.sim.t_end);
fprintf('  distance from home  %8.0f m     %8.0f m\n', dn(end), dy(end));
fprintf('  navigation error    %8.0f m     %8.0f m\n', Lno.nav_err(end), Lyes.nav_err(end));

fprintf('\nCoasting budget:\n');
for tc = [0 40 80 120]
    [~,k] = min(abs(Lyes.t - (Lyes.t(ka) + tc)));
    fprintf('  +%3d s : %6.0f m from home, nav error %6.0f m\n', ...
        tc, dy(k), Lyes.nav_err(k));
end

figure('Color','w');

subplot(1,2,1);
plot(Lno.east, Lno.north, 'r-', 'LineWidth', 1.8); hold on;
plot(Lyes.east, Lyes.north, 'b-', 'LineWidth', 1.8);
wps = cfg.mission.waypoints;
plot(wps(:,2), wps(:,1), 'ks', 'MarkerSize', 7, 'MarkerFaceColor', [.9 .9 .9]);
plot(0, 0, 'g^', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
plot(Lyes.east(ka), Lyes.north(ka), 'ko', 'MarkerSize', 10, ...
    'MarkerFaceColor', 'y', 'LineWidth', 1.5);
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)');
title('Spoofed: hijacked vs defended');
legend({'no response', 'detect and return', 'waypoints', 'home', 'detection'}, ...
    'Location', 'best');

subplot(1,2,2);
plot(Lno.t, dn, 'r-', 'LineWidth', 1.4); hold on;
plot(Lyes.t, dy, 'b-', 'LineWidth', 1.4);
plot(Lyes.t, Lyes.nav_err, 'b:', 'LineWidth', 1.2);
plot([Lyes.t(ka) Lyes.t(ka)], [0 3000], 'k:', 'LineWidth', 1.4);
grid on; xlabel('Time (s)'); ylabel('m');
title('Distance from home');
legend({'no response', 'with response', 'nav error (response)'}, 'Location', 'best');