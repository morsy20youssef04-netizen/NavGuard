function [meas, gnss] = gnss_measure(p_ned, gnss, cfg)
% GNSS_MEASURE  One epoch of pseudorange measurements.
%
%   rho = true range + clock bias + noise
%
% The clock bias is identical on every satellite, because they all share
% one receiver clock. That is what makes it solvable: treat it as a fourth
% unknown alongside the three position components. It is also why a 3-D fix
% needs four satellites rather than three.
%
% Ranging noise scales with C/N0, which falls with elevation - low
% satellites travel a longer atmospheric path and pick up more multipath.

dt = gnss.dt;
s  = gnss.sats;
n  = s.n;

% --- Clock propagates: drift plus a small random walk -----------------
gnss.b_clk = gnss.b_clk + gnss.d_clk*dt + gnss.sig_rw*sqrt(dt)*randn;

% --- Geometric range to each satellite --------------------------------
true_range = zeros(n, 1);
for i = 1:n
    true_range(i) = norm(s.pos_ned(:,i) - p_ned);
end

% --- C/N0 falls towards the horizon -----------------------------------
cn0 = cfg.gnss.cn0_zenith ...
    - cfg.gnss.cn0_slope * (1 - sin(s.el)) ...
    + cfg.gnss.cn0_sigma * randn(n,1);

% dB to a linear amplitude ratio: /20 because ranging error is an
% amplitude quantity, not a power quantity.
sigma = cfg.gnss.sigma_ura * 10.^((cfg.gnss.cn0_zenith - cn0)/20);

% --- The measurement ---------------------------------------------------
meas.rho   = true_range + gnss.b_clk + sigma .* randn(n,1);
meas.cn0   = cn0;
meas.sigma = sigma;
meas.el    = s.el;
meas.az    = s.az;
meas.u_ned = s.u_ned;
meas.sat_pos = s.pos_ned;
meas.valid = cn0 > cfg.gnss.cn0_track;   % receiver loses lock below this
meas.n     = n;
meas.b_clk = gnss.b_clk;                 % truth, for diagnostics only

end