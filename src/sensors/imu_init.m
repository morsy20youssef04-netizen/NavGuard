function imu_err = imu_init(cfg)
% IMU_INIT  Draw the per-flight IMU error parameters.
%
% Turn-on bias and scale factor are constant for a given flight but differ
% between flights - a real IMU has a different bias every time you power it
% on. That is why the Monte Carlo campaign in Stage 6 needs many trials:
% one flight only tells you about one particular IMU.
%
% Datasheets quote noise as a density (per root-hour or per root-Hz), so
% these are converted into per-sample standard deviations here.

d2r = pi/180;

% --- Turn-on bias, drawn once per flight ------------------------------
sig_gb = cfg.imu.gyro_bias0  * d2r / 3600;      % deg/h  -> rad/s
sig_ab = cfg.imu.accel_bias0 * cfg.env.g;       % g      -> m/s^2

imu_err.b_g = sig_gb * randn(3,1);
imu_err.b_a = sig_ab * randn(3,1);

% --- Scale factor error, also constant per flight ---------------------
imu_err.s_g = cfg.imu.gyro_sf  * randn(3,1);
imu_err.s_a = cfg.imu.accel_sf * randn(3,1);

% --- White noise, per sample ------------------------------------------
% sqrt(rate) appears because the datasheet specifies a noise density.
% Sampling faster means each sample averages over less time, so each
% individual sample is noisier.
imu_err.sig_g_wn = cfg.imu.gyro_arw  * d2r / 60 * sqrt(cfg.imu.rate);
imu_err.sig_a_wn = cfg.imu.accel_vrw / 60       * sqrt(cfg.imu.rate);

% --- Bias random walk rate ---------------------------------------------
imu_err.sig_g_rw = cfg.imu.gyro_brw  * d2r / 3600 / sqrt(3600);
imu_err.sig_a_rw = cfg.imu.accel_brw * cfg.env.g / sqrt(3600);

% Keep the initial values so drift can be measured against them.
imu_err.b_g0 = imu_err.b_g;
imu_err.b_a0 = imu_err.b_a;

end