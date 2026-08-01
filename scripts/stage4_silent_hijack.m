% STAGE4_SILENT_HIJACK  The demonstration Stage 4 exists for.
%
% One aircraft flies its mission unattacked. Another is smoothly spoofed
% from t = 150 s. The spoofed aircraft ends up far off course, and its
% filter never notices - NIS stays at its nominal value throughout.

clear; clc; close all;

cfg = ng_config();
cfg.sim.t_end = 250;

fprintf('Baseline...\n');
rng(5);
cfg.attack.type = 'none';
Lc = run_navguard_nav(cfg);

fprintf('Under smooth spoofing...\n');
rng(5);
cfg.attack.type = 'spoof';
La = run_navguard_nav(cfg);

a  = La.atk_active;
nb = La.nis(~isnan(La.nis) & ~a);
nd = La.nis(~isnan(La.nis) &  a);

fprintf('\n                        baseline    spoofed\n');
fprintf('  final nav error  : %8.2f m  %8.2f m\n', Lc.nav_err(end), La.nav_err(end));
fprintf('  NIS before attack: %8.2f    %8.2f\n', ...
    mean(Lc.nis(~isnan(Lc.nis))), mean(nb));
fprintf('  NIS during attack:      ---    %8.2f\n', mean(nd));
fprintf('\n  The filter cannot tell the difference.\n');

figure('Color','w');

subplot(1,2,1);
plot(Lc.east, Lc.north, 'g-', 'LineWidth', 1.8); hold on;
plot(La.east, La.north, 'r-', 'LineWidth', 1.8);
plot(La.east_est, La.north_est, 'b--', 'LineWidth', 1.0);
wps = cfg.mission.waypoints;
plot(wps(:,2), wps(:,1), 'ks', 'MarkerSize', 7, 'MarkerFaceColor', [.9 .9 .9]);
k0 = find(a, 1);
plot(La.east(k0), La.north(k0), 'ko', 'MarkerSize', 9, 'MarkerFaceColor', 'y');
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)');
title('Silent hijack');
legend({'unattacked', 'spoofed (true)', 'what it believes', 'waypoints', 'attack start'}, ...
    'Location', 'best');

subplot(1,2,2);
yyaxis left
plot(La.t, La.nav_err, 'r-', 'LineWidth', 1.5); hold on;
plot(Lc.t, Lc.nav_err, 'g-', 'LineWidth', 1.2);
ylabel('Navigation error (m)');
yyaxis right
plot(La.t(~isnan(La.nis)), La.nis(~isnan(La.nis)), 'b.', 'MarkerSize', 4);
plot([La.t(1) La.t(end)], [3 3], 'k--');
ylabel('NIS'); ylim([0 20]);
xline_at(La.t(k0));
grid on; xlabel('Time (s)');
title('Error grows, NIS does not');

function xline_at(x)
yl = ylim;
plot([x x], yl, 'k:', 'LineWidth', 1.5, 'HandleVisibility', 'off');
ylim(yl);
end