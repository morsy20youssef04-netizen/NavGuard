function cfg = ng_config()
% NG_CONFIG  Central parameter set for the NavGuard simulation.
%
% Every tunable number lives here. Nothing gets hardcoded into the physics
% or control code. Later stages add their own sub-structs to this file.
%
% SI units throughout: metres, seconds, radians.

d2r = pi / 180;

cfg.env.g = 9.80665;            % gravity, m/s^2

cfg.sim.dt    = 0.01;           % integrator step, s  (100 Hz)
cfg.sim.t_end = 400;            % run length, s

cfg.ac.Va_trim   = 20;          % nominal airspeed, m/s
cfg.ac.Va_min    = 12;          % floor, m/s
cfg.ac.Va_max    = 30;          % m/s
cfg.ac.tau_Va    = 3.0;         % airspeed loop time constant, s
cfg.ac.accel_max = 2.0;         % longitudinal accel limit, m/s^2

cfg.ac.tau_phi   = 0.35;        % roll loop time constant, s
cfg.ac.phi_max   = 35 * d2r;    % bank angle limit, rad
cfg.ac.p_max     = 120 * d2r;   % roll rate limit, rad/s

cfg.ac.tau_gam   = 1.20;        % flight path angle time constant, s
cfg.ac.gam_max   = 15 * d2r;    % climb/descent angle limit, rad
cfg.ac.q_max     = 30 * d2r;    % pitch rate limit, rad/s

cfg.ac.climb_rate_max = 3.0;    % m/s
cfg.ac.R_min = cfg.ac.Va_trim^2 / (cfg.env.g * tan(cfg.ac.phi_max));
cfg.mission.home = [0; 0];      % local origin, [North; East]
cfg.mission.alt0 = 100;         % initial altitude, m
cfg.mission.psi0 = 0;           % initial heading, rad (due North)
%% Guidance
cfg.guid.L1_gain = 2.5;         % L1 distance = gain * airspeed, s
cfg.guid.L1_min  = 30;          % m
cfg.guid.L1_max  = 150;         % m

cfg.guid.accept_rad  = 40;      % waypoint capture radius, m
cfg.guid.loiter_rad  = 150;     % loiter circle radius, m
cfg.guid.loiter_dir  = +1;      % +1 = clockwise from above
cfg.guid.k_orbit     = 2.0;     % orbit convergence gain
cfg.guid.k_psi_orbit = 1.2;     % heading error -> bank gain

%% Autopilot outer loops
cfg.ap.K_h = 0.35;              % altitude error -> climb rate, 1/s

%% Mission
cfg.mission.home = [0; 0];      % local origin, [North; East]
cfg.mission.alt0 = 100;         % initial altitude, m
cfg.mission.psi0 = 0;           % initial heading, rad (due North)

% Waypoints: [North (m), East (m), altitude (m)]
cfg.mission.waypoints = [ ...
    1000,    0,  120; ...
    1800,  800,  120; ...
    1800, 1800,  150; ...
     800, 2200,  150; ...
       0, 1400,  120; ...
       0,  300,  100];
end
