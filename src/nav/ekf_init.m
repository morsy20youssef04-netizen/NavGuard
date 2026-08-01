function ekf = ekf_init(p0, v0, R_n2b0, cfg)
% EKF_INIT  Initialise the navigation solution and the filter covariance.
%
%   ekf = ekf_init(p0, v0, R_n2b0, cfg)
%
% Holds two things:
%   - the navigation solution (position, velocity, attitude, bias estimates)
%     which the strapdown mechanization propagates
%   - the error covariance P and process noise Q, which the filter uses
%
% Initial uncertainties are set to roughly 3x the expected error. Being too
% confident is far more dangerous than being too uncertain: an overconfident
% filter rejects the measurements that would correct it, and can lock into
% a wrong solution permanently.

ie  = ekf_state_idx();
d2r = pi/180;
g   = cfg.env.g;

% --- Navigation solution ----------------------------------------------
ekf.p     = p0(:);
ekf.v     = v0(:);
ekf.R_n2b = R_n2b0;
ekf.b_a   = zeros(3,1);      % bias estimates start at zero: we do not
ekf.b_g   = zeros(3,1);      % know them, and the filter will learn them

% --- Initial covariance ------------------------------------------------
P0 = zeros(ie.n);
P0(ie.dp,  ie.dp)  = eye(3) * cfg.ekf.P0_pos^2;
P0(ie.dv,  ie.dv)  = eye(3) * cfg.ekf.P0_vel^2;
P0(ie.dth, ie.dth) = eye(3) * (cfg.ekf.P0_att * d2r)^2;
P0(ie.ba,  ie.ba)  = eye(3) * (cfg.ekf.P0_ba * g)^2;
P0(ie.bg,  ie.bg)  = eye(3) * (cfg.ekf.P0_bg * d2r/3600)^2;

ekf.P = P0;

% --- Process noise, straight from the IMU specification ---------------
dt = 1 / cfg.ekf.rate;

sig_a_wn = cfg.imu.accel_vrw / 60 * sqrt(cfg.imu.rate);
sig_g_wn = cfg.imu.gyro_arw * d2r / 60 * sqrt(cfg.imu.rate);
sig_a_rw = cfg.imu.accel_brw * g / sqrt(3600);
sig_g_rw = cfg.imu.gyro_brw * d2r / 3600 / sqrt(3600);

Q = zeros(ie.n);
Q(ie.dv,  ie.dv)  = eye(3) * sig_a_wn^2 * dt;
Q(ie.dth, ie.dth) = eye(3) * sig_g_wn^2 * dt;
Q(ie.ba,  ie.ba)  = eye(3) * sig_a_rw^2 * dt;
Q(ie.bg,  ie.bg)  = eye(3) * sig_g_rw^2 * dt;

% Position gets no process noise of its own. Position error does not grow
% spontaneously - it grows because velocity error is integrated into it,
% and that coupling lives in the state transition matrix, not here.

ekf.Q  = Q * cfg.ekf.Q_scale;
ekf.dt = dt;

end