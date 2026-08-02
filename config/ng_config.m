function cfg = ng_config()
% NG_CONFIG  Central parameter set for the NavGuard simulation.
%
% Every tunable number lives here. Nothing gets hardcoded into the physics
% or control code. Later stages add their own sub-structs to this file.
%
% SI units throughout: metres, seconds, radians.

d2r = pi / 180;

%% Environment
cfg.env.g = 9.80665;            % gravity, m/s^2

%% Simulation timing
cfg.sim.dt         = 0.01;      % integrator step, s  (100 Hz)
cfg.sim.t_end      = 400;       % run length, s
cfg.sim.guid_decim = 5;         % guidance every N steps -> 20 Hz

%% Airframe: a generic small fixed-wing UAV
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

%% IMU error model
% Industrial-grade MEMS, representative of what a small UAV carries.
cfg.imu.rate        = 100;      % Hz
cfg.imu.gyro_arw    = 0.3;      % angle random walk, deg/sqrt(h)
cfg.imu.gyro_bias0  = 20;       % turn-on bias, deg/h (1-sigma)
cfg.imu.gyro_brw    = 2.0;      % bias random walk, deg/h/sqrt(h)
cfg.imu.gyro_sf     = 500e-6;   % scale factor error, 1-sigma

cfg.imu.accel_vrw   = 0.05;     % velocity random walk, m/s/sqrt(h)
cfg.imu.accel_bias0 = 5e-3;     % turn-on bias, g (1-sigma)
cfg.imu.accel_brw   = 1e-4;     % bias random walk, g/sqrt(h)
cfg.imu.accel_sf    = 500e-6;   % scale factor error, 1-sigma

%% Random seed
cfg.sim.seed = 1;               % fixed for reproducibility
%% GNSS constellation
cfg.gnss.n_sats     = 10;       % satellites in view
cfg.gnss.mask_angle = 10;       % elevation mask, deg (below this, blocked)
cfg.gnss.orbit_alt  = 20200e3;  % GPS orbit altitude, m
cfg.gnss.R_earth    = 6371e3;   % mean Earth radius, m
%% GNSS measurement model
cfg.gnss.rate       = 5;        % fix rate, Hz
cfg.gnss.sigma_ura  = 2.0;      % ranging error at zenith, m
cfg.gnss.cn0_zenith = 48;       % C/N0 at zenith, dB-Hz
cfg.gnss.cn0_slope  = 12;       % C/N0 loss from zenith to horizon, dB
cfg.gnss.cn0_sigma  = 0.6;      % C/N0 measurement noise, dB
cfg.gnss.cn0_track  = 30;       % below this, the receiver loses lock

cfg.gnss.clk_bias0  = 1e-6;     % initial clock bias, s (1-sigma)
cfg.gnss.clk_drift  = 1e-9;     % clock drift rate, s/s (1-sigma)
cfg.gnss.clk_rw     = 1e-10;    % clock random walk, s/sqrt(s)

cfg.env.c           = 299792458;    % speed of light, m/s
%% EKF
cfg.ekf.rate   = 100;       % Hz, matched to the IMU
cfg.ekf.P0_pos = 10;        % initial position uncertainty, m
cfg.ekf.P0_vel = 1.0;       % m/s
cfg.ekf.P0_att = 2;         % deg
cfg.ekf.P0_ba  = 0.015;     % accel bias uncertainty, g (3x the IMU spec)
cfg.ekf.P0_bg  = 60;        % gyro bias uncertainty, deg/h (3x spec)
cfg.ekf.Q_scale = 1;        % process noise multiplier, for tuning studies
%% Attack model
cfg.attack.type    = 'none';    % none | jam | replay | spoof
cfg.attack.t_start = 150;       % s
cfg.attack.t_end   = inf;       % s

% Jamming: broadcast noise, C/N0 collapses across every satellite
cfg.attack.jam_cn0_drop = 10;   % dB - degrades GPS without denying it
cfg.attack.jam_ramp     = 5;    % s to reach full strength

% Replay: rebroadcast a delayed copy of the real signals
cfg.attack.replay_delay = 3.0;  % s

% Smooth spoofing: capture, then pull off slowly
cfg.attack.spoof_dir     = [1; 1];   % [North; East] direction
cfg.attack.spoof_rate    = 1.5;      % m/s of drift
cfg.attack.spoof_accel   = 0;        % m/s^2, if the pull accelerates
cfg.attack.spoof_capture = 10;       % s to ramp in
%% Integrity detectors
cfg.det.win_cn0   = 40;      % C/N0 baseline window, epochs
cfg.det.win_innov = 100;     % innovation window, epochs (20 s at 5 Hz)
cfg.det.k_cn0     = 4.0;     % sigmas of C/N0 drop for full score
cfg.det.k_clk     = 5.0;     % sigmas of clock rate anomaly
cfg.det.raim_pfa  = 1e-3;    % RAIM false alarm probability
cfg.det.nis_pfa   = 1e-3;    % NIS false alarm probability
cfg.det.k_drift   = 4.0;     % sigmas of innovation bias
cfg.det.sat_sigma = 1.0;     % satellites lost per sigma
%% Response to loss of integrity
cfg.resp.enable    = true;      % eject GPS and return home on alarm
cfg.resp.rth_alt   = 120;       % return-to-home altitude, m
cfg.resp.rth_rad   = 120;       % loiter radius once home, m
cfg.resp.reacquire = false;     % not implemented - see Stage 5 notes
%% Mission
cfg.mission.home = [0; 0];      % local origin, [North; East]
cfg.mission.alt0 = 100;         % initial altitude, m
cfg.mission.psi0 = 0;           % initial heading, rad (due North)

%% Detector fusion
cfg.fuse.tau    = 45.0;              % smoothing time constant, s
cfg.fuse.w      = [1.0 0.6 0.8 1.0 1.0];   % per-detector weights
cfg.fuse.corrob = 0.5;               % credit for a second agreeing detector
cfg.fuse.thr_hi = 0.42;              % raise the alarm above this
cfg.fuse.thr_lo = 0.25;              % clear it below this
cfg.fuse.dwell  = 3.0;               % s above thr_hi before alarming
cfg.fuse.clear  = 5.0;               % s below thr_lo before clearing

% Waypoints: [North (m), East (m), altitude (m)]
cfg.mission.waypoints = [ ...
    1000,    0,  120; ...
    1800,  800,  120; ...
    1800, 1800,  150; ...
    800, 2200,  150; ...
    0, 1400,  120; ...
    0,  300,  100];

end
