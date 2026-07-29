% STAGE1_BASELINE_FLIGHT  NavGuard Stage 1 demo.
%
% Flies the waypoint mission with perfect navigation - no sensor noise, no
% attack, no estimator. Establishes what "correct" looks like, so every
% later stage has an unambiguous reference to compare against.

clear; clc; close all;

cfg = ng_config();

fprintf('NavGuard Stage 1 - baseline flight\n');
fprintf('  duration  : %g s at %g Hz\n', cfg.sim.t_end, 1/cfg.sim.dt);
fprintf('  guidance  : %g Hz\n', 1/(cfg.sim.dt*cfg.sim.guid_decim));
fprintf('  waypoints : %d\n\n', size(cfg.mission.waypoints, 1));

tic;
log = run_navguard(cfg);
fprintf('Simulation finished in %.2f s\n\n', toc);

MODE   = ng_mission_modes();
is_leg = log.mode == MODE.WAYPOINT;
is_lo  = log.mode == MODE.LOITER;

fprintf('RMS cross-track (legs)  : %6.2f m\n', sqrt(mean(log.track_err(is_leg).^2)));
fprintf('Peak cross-track (legs) : %6.2f m\n', max(abs(log.track_err(is_leg))));
fprintf('Peak bank angle         : %6.2f deg\n', max(abs(log.phi))*180/pi);
fprintf('Peak load factor        : %6.4f g\n', max(sqrt(sum(log.f_b.^2,1)))/cfg.env.g);

if any(is_lo)
    fprintf('Mission complete at     : %6.1f s\n', log.t(find(is_lo,1)));
    fprintf('Loiter radial error     : %6.4f m\n', max(abs(log.track_err(end-3000:end))));
end

plot_stage1(log);