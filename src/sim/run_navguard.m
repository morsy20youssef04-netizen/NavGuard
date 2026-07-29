function log = run_navguard(cfg)
% RUN_NAVGUARD  Main simulation loop.
%
%   log = run_navguard(cfg)
%
% Stage 1 scope: truth dynamics, waypoint guidance, autopilot, and the
% noise-free IMU observables. Sensors, attacks, the EKF and the integrity
% monitor slot into the marked hook points in later stages without this
% loop structure changing.

ix = ng_state_idx();

dt = cfg.sim.dt;
N  = round(cfg.sim.t_end / dt) + 1;

x       = uav_init_state(cfg);
mission = mission_init(cfg);

% --- Preallocate the log ----------------------------------------------
log.t         = zeros(1, N);
log.x         = zeros(ix.n, N);
log.f_b       = zeros(3, N);
log.omega_b   = zeros(3, N);
log.a_ned     = zeros(3, N);
log.phi_cmd   = zeros(1, N);
log.gam_cmd   = zeros(1, N);
log.Va_cmd    = zeros(1, N);
log.h_cmd     = zeros(1, N);
log.track_err = zeros(1, N);
log.wp_idx    = zeros(1, N);
log.mode      = zeros(1, N);

guid = [];
u    = [];

% --- Main loop ---------------------------------------------------------
for k = 1:N

    % Guidance and autopilot at the decimated rate, zero-order held
    % between updates. k = 1 always lands on an update, so u is defined.
    if mod(k - 1, cfg.sim.guid_decim) == 0
        % [Stage 5 hook] the integrity monitor will force mission.mode to
        % RTH here, before the manager runs.
        [mission, guid] = mission_manager(x, mission, cfg);
        u = autopilot(x, guid, cfg);
    end

    xdot = uav_derivatives(x, u, cfg);
    imu  = uav_imu_truth(x, xdot, cfg);

    % [Stage 3 hook] corrupt imu here, generate the GNSS measurement, run
    % the EKF, and feed the estimated state to the controllers instead of x.

    log.t(k)          = (k - 1) * dt;
    log.x(:, k)       = x;
    log.f_b(:, k)     = imu.f_b;
    log.omega_b(:, k) = imu.omega_b;
    log.a_ned(:, k)   = imu.a_ned;
    log.phi_cmd(k)    = u.phi_cmd;
    log.gam_cmd(k)    = u.gam_cmd;
    log.Va_cmd(k)     = u.Va_cmd;
    log.h_cmd(k)      = guid.h_cmd;
    log.track_err(k)  = guid.track_err;
    log.wp_idx(k)     = guid.wp_idx;
    log.mode(k)       = guid.mode;

    if k == N
        break
    end

    x = rk4_step(@(xx) uav_derivatives(xx, u, cfg), x, dt);
    x(ix.psi) = wrap_pi(x(ix.psi));
end

% --- Convenience signals ----------------------------------------------
log.alt   = -log.x(ix.pd, :);
log.north =  log.x(ix.pn, :);
log.east  =  log.x(ix.pe, :);
log.Va    =  log.x(ix.Va, :);
log.psi   =  log.x(ix.psi, :);
log.gam   =  log.x(ix.gam, :);
log.phi   =  log.x(ix.phi, :);
log.N     =  N;
log.cfg   =  cfg;

end