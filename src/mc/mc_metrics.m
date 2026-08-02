function M = mc_metrics(R, thr_hi, dwell, prime)
% MC_METRICS  Detection and false alarm rates at one threshold.
%
% Re-applies the alarm logic offline to stored confidence traces, so a
% threshold sweep costs seconds instead of a new campaign per point.
%
% An alarm on an attacked run BEFORE the attack starts counts as a false
% alarm, not a detection. That distinction matters: without it, a detector
% that alarms constantly would score a perfect detection rate.

n = numel(R);
M.detected    = false(1,n);
M.t_detect    = nan(1,n);
M.err_detect  = nan(1,n);
M.false_alarm = false(1,n);

for i = 1:n
    ka = alarm_time(R(i).t, R(i).conf, thr_hi, dwell, prime);
    if isnan(ka), continue; end

    if R(i).attacked && R(i).t(ka) >= R(i).t_start
        M.detected(i)   = true;
        M.t_detect(i)   = R(i).t(ka) - R(i).t_start;
        M.err_detect(i) = R(i).nav_err(ka);
    else
        M.false_alarm(i) = true;
    end
end

a = [R.attacked];
M.Pd     = mean(M.detected(a));
M.Pfa    = mean(M.false_alarm(~a));
M.t_med  = median(M.t_detect(M.detected));
M.e_med  = median(M.err_detect(M.detected));
M.thr_hi = thr_hi;

end

% ------------------------------------------------------------------------
function ka = alarm_time(t, c, hi, dwell, prime)

ka = NaN;  ta = NaN;

for k = 1:numel(t)
    if t(k) < prime, continue; end
    if c(k) > hi
        if isnan(ta), ta = t(k); end
        if t(k) - ta >= dwell
            ka = k;  return
        end
    else
        ta = NaN;
    end
end

end