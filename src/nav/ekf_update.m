function [ekf, innov] = ekf_update(ekf, z_pos, R_meas, cfg)
% EKF_UPDATE  Correct the navigation solution with a GNSS position fix.
%
%   [ekf, innov] = ekf_update(ekf, z_pos, R_meas, cfg)
%
% GPS measures position only, but the correlations built up in P during
% prediction spread the correction across all fifteen states - which is how
% a position measurement ends up estimating a gyro bias.
%
% Attitude error is defined in the NED frame. That choice has to match
% ekf_predict: F(dth,bg) = -R_b2n there, and the correction right-multiplies
% here. Mixing NED and body conventions gives a filter that runs, keeps P
% symmetric and positive definite, and is completely wrong.

ie = ekf_state_idx();

% --- Measurement model: position is observed directly -----------------
H = zeros(3, ie.n);
H(:, ie.dp) = eye(3);

% --- Innovation: what the world says minus what we predicted ----------
% The only place external information enters the filter. Stage 5 watches
% this for spoofing: a spoofer pulling the aircraft off course produces a
% persistent, growing innovation.
y = z_pos(:) - ekf.p;

% --- Kalman gain: what fraction of the disagreement is our fault? ------
S = H * ekf.P * H.' + R_meas;
K = ekf.P * H.' / S;

dx = K * y;

% --- Apply the correction ----------------------------------------------
ekf.p   = ekf.p   + dx(ie.dp);
ekf.v   = ekf.v   + dx(ie.dv);
ekf.b_a = ekf.b_a + dx(ie.ba);
ekf.b_g = ekf.b_g + dx(ie.bg);

% Attitude correction: a small rotation, applied on the right because the
% error is expressed in NED.
dth = dx(ie.dth);
ang = norm(dth);
if ang > 1e-12
    ax = dth / ang;
    dR = eye(3) + sin(ang)*skew(ax) + (1-cos(ang))*(skew(ax)^2);
else
    dR = eye(3) + skew(dth);
end
ekf.R_n2b = ekf.R_n2b * dR.';

[U, ~, V] = svd(ekf.R_n2b);
ekf.R_n2b = U * V.';

% --- Covariance update, Joseph form -----------------------------------
% Longer than P = (I-KH)P but guaranteed to stay symmetric positive
% definite under rounding. Standard practice in flight software.
I   = eye(ie.n);
IKH = I - K*H;
ekf.P = IKH * ekf.P * IKH.' + K * R_meas * K.';
ekf.P = 0.5 * (ekf.P + ekf.P.');

% --- Diagnostics --------------------------------------------------------
% NIS follows chi-square with 3 dof when the filter is consistent. Mean far
% above 3 means the filter is overconfident; far below means it is wasting
% information. Stage 5 uses this as a spoofing detector.
innov.y    = y;
innov.S    = S;
innov.nis  = y.' / S * y;
innov.norm = y ./ sqrt(diag(S));

end