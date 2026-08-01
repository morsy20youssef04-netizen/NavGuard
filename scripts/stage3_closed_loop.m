% STAGE3_CLOSED_LOOP  Step 3.8 - flying on the estimate.
%
% Compares against the Stage 1 perfect-navigation baseline. The cost of
% real sensors should be small, because the guidance loop rejects most of
% the slowly-varying navigation error.

clear; clc; close all;

cfg = ng_config();
rng(5);

MODE = ng_mission_modes();

fprintf('Running with real sensors...\n');
L = run_navguard_nav(cfg);

fprintf('Running perfect-navigation baseline...\n');
Lp = run_navguard(cfg);

leg  = L.mode  == MODE.WAYPOINT;
legp = Lp.mode == MODE.WAYPOINT;

fprintf('\n                        real sensors   perfect nav\n');
fprintf('  cross-track RMS  :  %8.2f m     %8.2f m\n', ...
    sqrt(mean(L.track_err(leg).^2)), sqrt(mean(Lp.track_err(legp).^2)));
fprintf('  cross-track peak :  %8.2f m     %8.2f m\n', ...
    max(abs(L.track_err(leg))), max(abs(Lp.track_err(legp))));

kL  = find(L.mode  == MODE.LOITER, 1);
kLp = find(Lp.mode == MODE.LOITER, 1);
if ~isempty(kL)
    fprintf('  mission complete :  %8.1f s     %8.1f s\n', L.t(kL), Lp.t(kLp));
end

fprintf('\n  navigation error : RMS %.2f m, max %.2f m\n', ...
    sqrt(mean(L.nav_err.^2)), max(L.nav_err));

n = L.nis(~isnan(L.nis));
fprintf('  NIS mean %.2f (expect 3), %.1f%% above the 95%% gate\n', ...
    mean(n), 100*mean(n > 7.815));

figure('Color','w');

subplot(2,2,[1 3]);
plot(Lp.east, Lp.north, 'k:', 'LineWidth', 1.2); hold on;
plot(L.east, L.north, 'b-', 'LineWidth', 1.4);
plot(L.east_est, L.north_est, 'r--', 'LineWidth', 0.8);
wps = cfg.mission.waypoints;
plot(wps(:,2), wps(:,1), 'ks', 'MarkerSize', 7, 'MarkerFaceColor', [.9 .9 .9]);
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)'); title('Ground track');
legend({'perfect nav', 'true (real sensors)', 'what the filter believes'}, ...
    'Location', 'best');

subplot(2,2,2);
plot(L.t, L.nav_err, 'b-', 'LineWidth', 1.1); hold on;
plot(L.t, L.p_sigma, 'r--', 'LineWidth', 1.1); grid on;
xlabel('Time (s)'); ylabel('m'); title('Navigation error vs filter 1-\sigma');
legend({'actual', 'claimed'});

subplot(2,2,4);
te = L.track_err;  te(~leg) = NaN;
tp = Lp.track_err; tp(~legp) = NaN;
plot(L.t, tp, 'k:', 'LineWidth', 1.2); hold on;
plot(L.t, te, 'b-', 'LineWidth', 1.1); grid on;
xlabel('Time (s)'); ylabel('m'); title('Cross-track error');
legend({'perfect nav', 'real sensors'});
% --- Tuning sweep: what does getting Q wrong look like? ---------------
fprintf('\nQ SCALING SWEEP\n');
fprintf('  scale    NIS mean   nav RMS   diagnosis\n');

for s = [0.01 0.1 1 10 100]
    c = ng_config();
    c.sim.t_end = 150;
    rng(5);
    c.ekf.Q_scale = s;
    Ls = run_navguard_nav(c);
    ns = Ls.nis(~isnan(Ls.nis));

    if mean(ns) > 6
        d = 'overconfident';
    elseif mean(ns) < 1.5
        d = 'underconfident';
    else
        d = 'consistent';
    end

    fprintf('  %6.2f  %9.2f  %8.2f m   %s\n', ...
        s, mean(ns), sqrt(mean(Ls.nav_err.^2)), d);
end