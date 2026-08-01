function gnss = gnss_init(cfg)
% GNSS_INIT  Set up the receiver state for one flight.
%
% Clock bias and drift are drawn per flight, like the IMU biases. A real
% receiver powers on with an unknown clock offset every time.
%
% Everything is carried in metres rather than seconds: multiplying by c
% once here means the rest of the code never has to think about units.

c = cfg.env.c;

gnss.sats   = sat_constellation(cfg);
gnss.b_clk  = cfg.gnss.clk_bias0 * c * randn;   % clock bias, m
gnss.d_clk  = cfg.gnss.clk_drift * c * randn;   % clock drift, m/s
gnss.sig_rw = cfg.gnss.clk_rw * c;              % clock random walk
gnss.dt     = 1 / cfg.gnss.rate;

end