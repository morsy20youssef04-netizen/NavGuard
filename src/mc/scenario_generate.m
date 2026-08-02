function cfg = scenario_generate(cfg, i, attacked)
% SCENARIO_GENERATE  One randomised Monte Carlo scenario.
%
% Seeded from the trial index, so the campaign is reproducible: trial 47
% gives the same scenario every time it is run.
%
% Attack type cycles rather than being drawn randomly, so each type gets an
% equal share of trials. Random selection would leave the count per type
% varying, and the per-type detection rates would then have different
% confidence intervals for no good reason.

rand('seed', 10000+i);  randn('seed', 10000+i);
cfg.sim.seed = 10000+i;

if ~attacked
    cfg.attack.type = 'none';
    return
end

types = {'jam', 'replay', 'spoof'};
cfg.attack.type = types{1 + mod(i, 3)};

% Onset varies so detection is not always tested at the same point in the
% mission - geometry, altitude and turn state all differ across the flight.
cfg.attack.t_start = 120 + 60*rand;

switch cfg.attack.type
    case 'jam'
        cfg.attack.jam_cn0_drop = 6 + 6*rand;      % dB
    case 'replay'
        cfg.attack.replay_delay = 1.0 + 4.0*rand;  % s
    case 'spoof'
        cfg.attack.spoof_rate = 0.5 + 2.5*rand;    % m/s
        th = 2*pi*rand;
        cfg.attack.spoof_dir = [cos(th); sin(th)];
end

end