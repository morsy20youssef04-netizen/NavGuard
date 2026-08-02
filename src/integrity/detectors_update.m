function [det, s] = detectors_update(det, meas, fix, innov, t, cfg)
% DETECTORS_UPDATE  Run all five integrity detectors on one GNSS epoch.
%
% Returns a normalised score per detector, 0 to 1, where 1 means the test
% statistic has reached its threshold. Normalising lets scores of very
% different units be fused in the next step.
%
% Each detector watches something different, because no single measurement
% catches every attack:
%
%   A cn0   - jamming raises the noise floor, so C/N0 falls on every
%             satellite at once. Nature does not do that.
%   B clock - a spoofer's timing rarely matches the receiver's existing
%             clock solution, so takeover produces a rate anomaly.
%   C raim  - a faulty satellite does not fit the others. Note this does
%             NOT catch a coherent spoofer, whose fake ranges are mutually
%             consistent by construction.
%   D nis   - GPS disagreeing with the filter's prediction. Catches sudden
%             shifts. Misleading under jamming, where R grows and NIS falls.
%   E drift - the persistent bias in innovation that a slow pull-off
%             produces. This is the only detector that sees smooth spoofing.

det.k = det.k + 1;

s  = zeros(5,1);
st = zeros(5,1);

%% ---- A: signal quality ------------------------------------------------
% Two features, because either alone is defeated by jamming.
%
% Averaging C/N0 over tracked satellites suffers survivorship bias: as a
% jammer knocks out the weakest satellites, the survivors are the strongest
% ones, so the average RISES and the detector concludes all is well. That
% failure was observed directly - the statistic peaked at 3.6 during the
% ramp and collapsed to 0 once satellites started dropping out.
%
% Losing satellites is therefore its own signal. A real receiver knows from
% the almanac which satellites should be visible.
cn0_now = mean(meas.cn0(meas.valid));
n_now   = sum(meas.valid);

if numel(det.cn0_buf) >= 10
    % Median and a fixed spec sigma, not the sample mean and sd. Using the
    % sample sd fails badly: as a jammer ramps up, the ramp itself enters
    % the buffer, sd inflates, and the statistic collapses exactly when it
    % should be firing.
    mu   = median(det.cn0_buf);
    sd   = cfg.gnss.cn0_sigma;
    st_a = max(0, (mu - cn0_now)/sd);

    n0   = median(det.nsat_buf);
    st_b = max(0, n0 - n_now) / cfg.det.sat_sigma;

    st(1) = max(st_a, st_b);
    s(1)  = min(1, st(1)/cfg.det.k_cn0);
end

% Only update the baseline while nothing looks wrong. An adaptive baseline
% that keeps learning during an attack quietly adapts TO the attack.
if st(1) < 1.0
    det.cn0_buf(end+1)  = cn0_now;
    det.nsat_buf(end+1) = n_now;
    if numel(det.cn0_buf) > det.n_cn0
        det.cn0_buf(1)  = [];
        det.nsat_buf(1) = [];
    end
end

%% ---- B: clock bias jump ---------------------------------------------
% A real receiver clock drifts slowly and smoothly. A spoofer taking over
% usually causes a step, because their timing does not match the existing
% solution.
if ~isnan(det.clk_prev)
    dtc  = max(t - det.clk_t, 1e-6);
    rate = (fix.b - det.clk_prev)/dtc;

    % Expected spread of the rate estimate: clock random walk, plus the
    % noise in each individual clock estimate differenced over dtc.
    sd_rate = sqrt( (cfg.gnss.clk_rw*cfg.env.c)^2/dtc + ...
                    (2*mean(meas.sigma))^2/dtc^2 );

    st(2) = abs(rate)/max(sd_rate, 1e-9);
    s(2)  = min(1, st(2)/cfg.det.k_clk);
end
det.clk_prev = fix.b;
det.clk_t    = t;

%% ---- C: RAIM residual -----------------------------------------------
% Chi-square with (n-4) degrees of freedom, verified in Step 3.4. The
% threshold comes from the distribution, so the false alarm rate is known
% by construction rather than tuned.
if fix.dof > 0
    thr   = chi2_thresh(fix.dof, cfg.det.raim_pfa);
    st(3) = fix.ssr;
    s(3)  = min(1, max(0, (fix.ssr - fix.dof)/(thr - fix.dof)));
end

%% ---- D: EKF innovation ----------------------------------------------
thr_nis = chi2_thresh(3, cfg.det.nis_pfa);
st(4) = innov.nis;
s(4)  = min(1, max(0, (innov.nis - 3)/(thr_nis - 3)));

%% ---- E: innovation bias, the smooth-spoofing detector ---------------
% Noise averages to zero. A spoofer pulling in one direction leaves a
% persistent bias in the innovation, because the filter always lags the
% moving lie slightly.
%
% Over N samples the mean of a normalised innovation should be N(0, 1/N),
% so sqrt(N)*|mean| is a standard normal test statistic. Averaging is what
% pulls a signal far below the per-sample noise floor into view.
det.inn_buf(:,end+1) = innov.norm(:);
if size(det.inn_buf,2) > det.n_inn
    det.inn_buf(:,1) = [];
end

N = size(det.inn_buf,2);
if N >= 20
    mbar  = mean(det.inn_buf, 2);
    st(5) = sqrt(N) * norm(mbar);
    s(5)  = min(1, max(0, st(5)/cfg.det.k_drift));
end

det.score = s;
det.stat  = st;

end

% ------------------------------------------------------------------------
function x = chi2_thresh(k, ~)
% Chi-square critical values at p = 1e-3, for 1 to 10 degrees of freedom.
% Tabulated rather than computed, to avoid needing the Statistics Toolbox.

tbl_dof = 1:10;
tbl     = [10.83 13.82 16.27 18.47 20.52 22.46 24.32 26.12 27.88 29.59];

x = interp1(tbl_dof, tbl, min(max(k,1),10), 'linear');

end