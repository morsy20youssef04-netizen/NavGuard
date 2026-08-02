function fus = fusion_update(fus, s, t, dt_meas, cfg)
% FUSION_UPDATE  Combine five detector scores into one alarm decision.
%
% Three stages: smooth, combine, then hysteresis.
%
% SMOOTHING is what makes the whole thing work. Individual detectors spike
% to threshold several times a minute with no attack present - a raw score
% is unusable. An attack is persistent; noise is not. A 45 s time constant
% was chosen by measuring the separation between the nominal and attacked
% confidence distributions: below about 30 s they overlap, and no threshold
% exists that separates them.
%
% COMBINATION takes the strongest detector plus partial credit for the
% second. Probabilistic fusion (noisy-OR) was tried first and false-alarmed
% constantly, because five detectors idling at 0.2 combine to 0.67.
%
% HYSTERESIS uses two thresholds and a dwell time, so a brief excursion
% does not latch an alarm and brief noise does not clear one.

% --- Smooth ------------------------------------------------------------
a = exp(-dt_meas / cfg.fuse.tau);
fus.sm = a*fus.sm + (1-a)*s(:);

% --- Combine -----------------------------------------------------------
w  = cfg.fuse.w(:) .* fus.sm;
w  = min(max(w, 0), 1);
ws = sort(w, 'descend');
fus.conf = ws(1) + cfg.fuse.corrob * ws(2) * (1 - ws(1));

% --- Priming -----------------------------------------------------------
% The detectors need time to build their baselines, and the EKF needs time
% to converge. Alarming before either is settled guarantees false alarms.
if ~fus.primed
    if t > 30
        fus.primed = true;
    end
    fus.alarm = false;
    return
end

% --- Hysteresis --------------------------------------------------------
if ~fus.alarm
    if fus.conf > cfg.fuse.thr_hi
        if isnan(fus.t_above), fus.t_above = t; end
        if (t - fus.t_above) >= cfg.fuse.dwell
            fus.alarm   = true;
            fus.t_below = NaN;
        end
    else
        fus.t_above = NaN;
    end
else
    if fus.conf < cfg.fuse.thr_lo
        if isnan(fus.t_below), fus.t_below = t; end
        if (t - fus.t_below) >= cfg.fuse.clear
            fus.alarm   = false;
            fus.t_above = NaN;
        end
    else
        fus.t_below = NaN;
    end
end

end