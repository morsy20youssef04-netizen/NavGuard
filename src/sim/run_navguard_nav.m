function log = run_navguard_nav(cfg)
% RUN_NAVGUARD_NAV  Closed-loop simulation flying on the EKF estimate.
%
%   log = run_navguard_nav(cfg)
%
% Same mission as run_navguard, but the controllers read the filter's
% estimate instead of the truth state. The truth is still simulated - it is
% just no longer visible to the aircraft.
%
% This is what makes Stage 4 meaningful: an attack can only cause harm if
% the aircraft acts on corrupted information.
%
% [Stage 4 hook] the attack model corrupts the GNSS measurement below.
% [Stage 5 hook] the integrity monitor decides whether to accept the fix.

ix = ng_state_idx();
ie = ekf_state_idx();

dt    = cfg.sim.dt;
N     = round(cfg.sim.t_end / dt) + 1;
gstep = round((1/cfg.gnss.rate) / dt);

x       = uav_init_state(cfg);
mission = mission_init(cfg);
imu_err = imu_init(cfg);
gnss    = gnss_init(cfg);
atk = attack_init(cfg);
det = detector_init(cfg);
fus = fusion_init(cfg);
MODEC = ng_mission_modes();
% The filter starts aligned. A real system needs an alignment phase; that
% is out of scope here, and Stage 3.7 showed convergence from a 5 m error
% takes about 50 seconds anyway.
v0 = [x(ix.Va)*cos(x(ix.gam))*cos(x(ix.psi)); ...
      x(ix.Va)*cos(x(ix.gam))*sin(x(ix.psi)); ...
     -x(ix.Va)*sin(x(ix.gam))];
R0  = euler_to_dcm(x(ix.phi), x(ix.gam), x(ix.psi));
ekf = ekf_init(x(ix.pn:ix.pd), v0, R0, cfg);

log.t         = zeros(1,N);
log.x         = zeros(ix.n,N);
log.x_est     = zeros(ix.n,N);
log.f_b       = zeros(3,N);
log.omega_b   = zeros(3,N);
log.a_ned     = zeros(3,N);
log.track_err = zeros(1,N);
log.h_cmd     = zeros(1,N);
log.mode      = zeros(1,N);
log.wp_idx    = zeros(1,N);
log.p_sigma   = zeros(1,N);
log.nis       = nan(1,N);
log.gps_ok    = false(1,N);
log.atk_active = false(1,N);
log.cn0_min    = nan(1,N);
log.n_sats     = nan(1,N);
log.fix_err    = nan(1,N);
log.b_a       = zeros(3,N);
log.b_g       = zeros(3,N);
log.det_score = nan(5,N);
log.det_stat  = nan(5,N);
log.conf  = nan(1,N);
log.alarm = false(1,N);

guid = [];  u = [];

for k = 1:N

    x_est = ekf_to_state(ekf, cfg);
    % [Stage 5] loss of integrity: abandon the mission and turn for home.
    if cfg.resp.enable && fus.alarm && mission.mode ~= MODEC.RTH && mission.mode ~= MODEC.LOITER
        mission.mode      = MODEC.RTH;
        mission.leg_start = [x_est(ix.pn); x_est(ix.pe)];
    end

    if mod(k-1, cfg.sim.guid_decim) == 0
        [mission, guid] = mission_manager(x_est, mission, cfg);
        u = autopilot(x_est, guid, cfg);
    end

    % --- Truth propagates, unseen by the aircraft ---------------------
    xdot = uav_derivatives(x, u, cfg);
    imu  = uav_imu_truth(x, xdot, cfg);

    % --- Navigation ---------------------------------------------------
    [imu_meas, imu_err] = imu_error_model(imu, imu_err, cfg);
    ekf = ekf_predict(ekf, imu_meas, cfg);

    if mod(k-1, gstep) == 0
        p_true = x(ix.pn:ix.pd);
        [m, gnss] = gnss_measure(p_true, gnss, cfg);
[m, atk] = attack_apply(m, p_true, (k-1)*dt, atk, cfg);
        fix = gnss_leastsq(m, [ekf.p; 0], cfg);
        use_gps = fix.ok && ~(cfg.resp.enable && fus.alarm);
        
        if use_gps
            sr = mean(m.sigma(m.valid));
            R_meas = diag([(fix.dop.HDOP*sr)^2/2, ...
                           (fix.dop.HDOP*sr)^2/2, ...
                           (fix.dop.VDOP*sr)^2]);
            [ekf, innov] = ekf_update(ekf, fix.p, R_meas, cfg);
            log.nis(k)    = innov.nis;
            log.gps_ok(k) = true;
            log.cn0_min(k) = min(m.cn0);
            log.n_sats(k)  = sum(m.valid);
            log.fix_err(k) = norm(fix.p - p_true);
            [det, dsc] = detectors_update(det, m, fix, innov, (k-1)*dt, cfg);
            log.det_score(:,k) = dsc;
            log.det_stat(:,k)  = det.stat;
            fus = fusion_update(fus, dsc, (k-1)*dt, 1/cfg.gnss.rate, cfg);
            log.conf(k) = fus.conf;
            log.cn0_min(k) = min(m.cn0);
            log.n_sats(k)  = sum(m.valid);
            log.fix_err(k) = norm(fix.p - p_true);
        end
    end

    log.t(k)         = (k-1)*dt;
    log.atk_active(k) = atk.active;
    log.alarm(k) = fus.alarm;
    log.x(:,k)       = x;
    log.x_est(:,k)   = x_est;
    log.f_b(:,k)     = imu.f_b;
    log.omega_b(:,k) = imu.omega_b;
    log.a_ned(:,k)   = imu.a_ned;
    log.track_err(k) = guid.track_err;
    log.h_cmd(k)     = guid.h_cmd;
    log.mode(k)      = guid.mode;
    log.wp_idx(k)    = guid.wp_idx;
    log.p_sigma(k)   = sqrt(trace(ekf.P(ie.dp, ie.dp)));
    log.b_a(:,k)     = ekf.b_a;
    log.b_g(:,k)     = ekf.b_g;

    if k == N, break; end

    x = rk4_step(@(xx) uav_derivatives(xx, u, cfg), x, dt);
    x(ix.psi) = wrap_pi(x(ix.psi));
end

log.north = log.x(ix.pn,:);  log.east = log.x(ix.pe,:);
log.alt   = -log.x(ix.pd,:); log.Va   = log.x(ix.Va,:);
log.psi   = log.x(ix.psi,:); log.gam  = log.x(ix.gam,:);
log.phi   = log.x(ix.phi,:);

log.north_est = log.x_est(ix.pn,:);
log.east_est  = log.x_est(ix.pe,:);
log.alt_est   = -log.x_est(ix.pd,:);

log.nav_err = sqrt(sum((log.x(ix.pn:ix.pd,:) - log.x_est(ix.pn:ix.pd,:)).^2, 1));

log.N   = N;
log.cfg = cfg;

end