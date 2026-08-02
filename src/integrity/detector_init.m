function det = detector_init(cfg)
% DETECTOR_INIT  State for the five integrity detectors.
%
% Buffers are carried in the struct rather than in persistent variables, so
% Stage 6 can run 500 trials in a loop without contamination.

det.n_cn0 = cfg.det.win_cn0;
det.n_inn = cfg.det.win_innov;

det.cn0_buf  = [];
det.nsat_buf = [];
det.clk_prev = NaN;
det.clk_t    = NaN;
det.inn_buf  = [];
det.k        = 0;

det.names = {'cn0', 'clock', 'raim', 'nis', 'drift'};
det.score = zeros(5,1);
det.stat  = zeros(5,1);

end