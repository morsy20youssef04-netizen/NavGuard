function R = mc_run(n_atk, n_clean, cfg0)
% MC_RUN  Monte Carlo campaign.
%
%   R = mc_run(n_atk, n_clean)
%
% Stores the full confidence trace for every scenario rather than a
% pass/fail verdict. That is what makes the ROC curve cheap: sweeping fifty
% thresholds becomes fifty passes over stored data instead of fifty
% campaigns.
%
% Response is disabled. The ROC measures DETECTION performance, and if the
% aircraft rejected GPS and turned home mid-run, the later part of the
% trace would no longer be a clean test of the detector.

if nargin < 3, cfg0 = ng_config(); end

% 50 Hz: half the cost of 100 Hz for the same detection performance. All
% three rates must be set together - the IMU noise model scales with rate,
% and changing only cfg.sim.dt produces a filter that false-alarms on
% clean flight.
cfg0.sim.dt         = 0.02;
cfg0.imu.rate       = 1/cfg0.sim.dt;
cfg0.ekf.rate       = 1/cfg0.sim.dt;
cfg0.sim.guid_decim = 3;
cfg0.sim.t_end      = 300;

N = n_atk + n_clean;
R = struct('type',{},'t_start',{},'conf',{},'t',{},'nav_err',{}, ...
    'attacked',{},'strength',{});

t0 = tic;
for i = 1:N
    attacked = i <= n_atk;
    cfg = scenario_generate(cfg0, i, attacked);
    cfg.resp.enable = false;

    L  = run_navguard_nav(cfg);
    ok = ~isnan(L.conf);

    R(i).type     = cfg.attack.type;
    R(i).t_start  = cfg.attack.t_start;
    R(i).attacked = attacked;
    R(i).t        = L.t(ok);
    R(i).conf     = L.conf(ok);
    R(i).nav_err  = L.nav_err(ok);

    if attacked
        switch cfg.attack.type
            case 'jam',    R(i).strength = cfg.attack.jam_cn0_drop;
            case 'replay', R(i).strength = cfg.attack.replay_delay;
            case 'spoof',  R(i).strength = cfg.attack.spoof_rate;
        end
    else
        R(i).strength = 0;
    end

    if mod(i,10) == 0
        el = toc(t0);
        fprintf('  %d/%d  (%.1f s/run, %.0f s remaining)\n', ...
            i, N, el/i, el/i*(N-i));
    end
end

end