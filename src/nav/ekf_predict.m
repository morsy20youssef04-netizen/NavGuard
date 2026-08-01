function ekf = ekf_predict(ekf, imu_meas, cfg)
% EKF_PREDICT  Strapdown mechanization and covariance propagation.
%
% Two things happen per IMU sample:
%   1. the navigation solution dead-reckons forward
%   2. the error covariance grows, because nothing corrected it
%
% Known limitation: the attitude update treats angular rate as constant
% across the step. During rapid rolls that assumption breaks down, giving
% first-order error - about 0.25 deg after one turn at 100 Hz, halving each
% time the rate doubles. Real IMUs avoid this by outputting integrated
% delta angles rather than instantaneous rates. Here the GPS update bounds
% it, and its magnitude is small next to the sensor biases.

ie    = ekf_state_idx();
dt    = ekf.dt;
g_ned = [0; 0; cfg.env.g];

% --- Remove the estimated biases --------------------------------------
% Every bit of bias the filter has learned is subtracted here, so it never
% enters the integration.
f_b = imu_meas.f_b     - ekf.b_a;
w_b = imu_meas.omega_b - ekf.b_g;

% --- Specific force into NED ------------------------------------------
% The strapdown equation verified in Stage 1: R'f + g = a_ned
R_b2n = ekf.R_n2b.';
a_ned = R_b2n * f_b + g_ned;

% --- Position and velocity ---------------------------------------------
p_new = ekf.p + ekf.v*dt + 0.5*a_ned*dt^2;
v_new = ekf.v + a_ned*dt;

% --- Attitude: rotate through the measured increment -------------------
% Rodrigues' formula for the rotation matrix of a rotation vector.
dtheta = w_b * dt;
ang    = norm(dtheta);
if ang > 1e-12
    ax = dtheta / ang;
    dR = eye(3) + sin(ang)*skew(ax) + (1-cos(ang))*(skew(ax)^2);
else
    dR = eye(3) + skew(dtheta);
end
R_n2b_new = dR.' * ekf.R_n2b;

% Rounding slowly breaks orthonormality over thousands of multiplications.
% The SVD snaps back to the nearest true rotation matrix.
[U, ~, V] = svd(R_n2b_new);
R_n2b_new = U * V.';

ekf.p     = p_new;
ekf.v     = v_new;
ekf.R_n2b = R_n2b_new;

% --- Error dynamics ----------------------------------------------------
% Each block says how one error feeds another. These off-diagonal terms are
% what make bias estimation possible: GPS measures position, and this chain
% of correlations is how that ends up correcting a gyro bias.
F = zeros(ie.n);
F(ie.dp,  ie.dv)  =  eye(3);                    % velocity error integrates
F(ie.dv,  ie.dth) = -skew(R_b2n * f_b);         % tilt leaks gravity
F(ie.dv,  ie.ba)  = -R_b2n;                     % accel bias corrupts accel
F(ie.dth, ie.bg)  = -R_b2n;    % attitude error is defined in NED                    % gyro bias corrupts attitude
% Bias states are modelled as random walks, so their rows stay zero.

Phi = eye(ie.n) + F*dt + 0.5*(F*dt)^2;

ekf.P = Phi * ekf.P * Phi.' + ekf.Q;

% Force symmetry. P is symmetric mathematically, but rounding breaks it,
% and an asymmetric P eventually goes non-positive-definite and diverges.
ekf.P = 0.5 * (ekf.P + ekf.P.');

end