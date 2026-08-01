function [imu_meas, imu_err] = imu_error_model(imu_true, imu_err, cfg)
% IMU_ERROR_MODEL  Corrupt perfect IMU output into a realistic measurement.
%
%   measured = (1 + scale_factor) * true + bias + white noise
%
% Error state goes in and out rather than living in a persistent variable,
% for the same reason the mission manager works that way: Stage 6 runs 500
% trials in a loop, and leftover state between runs would silently corrupt
% the campaign.

dt = 1 / cfg.imu.rate;

% --- Bias wanders slowly (temperature, ageing) ------------------------
imu_err.b_g = imu_err.b_g + imu_err.sig_g_rw * sqrt(dt) * randn(3,1);
imu_err.b_a = imu_err.b_a + imu_err.sig_a_rw * sqrt(dt) * randn(3,1);

% --- Corrupt the measurement ------------------------------------------
imu_meas.omega_b = (1 + imu_err.s_g) .* imu_true.omega_b ...
    + imu_err.b_g ...
    + imu_err.sig_g_wn * randn(3,1);

imu_meas.f_b     = (1 + imu_err.s_a) .* imu_true.f_b ...
    + imu_err.b_a ...
    + imu_err.sig_a_wn * randn(3,1);

end