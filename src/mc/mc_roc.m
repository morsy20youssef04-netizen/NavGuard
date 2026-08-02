function [roc, best] = mc_roc(R, thr_list, dwell, prime)
% MC_ROC  Detection rate against false alarm rate over a threshold sweep.
%
% Cheap because mc_run stored the full confidence trace per scenario: each
% threshold is one pass over stored data, not a new campaign.

if nargin < 2 || isempty(thr_list), thr_list = linspace(0.1, 0.95, 40); end
if nargin < 3, dwell = 3.0; end
if nargin < 4, prime = 30;  end

n = numel(thr_list);
roc.thr = thr_list;
roc.Pd  = zeros(1,n);
roc.Pfa = zeros(1,n);
roc.t   = nan(1,n);
roc.e   = nan(1,n);

for i = 1:n
    M = mc_metrics(R, thr_list(i), dwell, prime);
    roc.Pd(i)  = M.Pd;
    roc.Pfa(i) = M.Pfa;
    roc.t(i)   = M.t_med;
    roc.e(i)   = M.e_med;
end

% Operating point: highest detection rate with a false alarm rate at or
% below 5 percent. Choosing by "closest to the top-left corner" is common
% but arbitrary - it implies a specific and usually unstated trade between
% the two error types.
ok = roc.Pfa <= 0.05;
if any(ok)
    idx = find(ok & roc.Pd == max(roc.Pd(ok)), 1);
else
    [~, idx] = min(roc.Pfa);
end

best.thr = roc.thr(idx);
best.Pd  = roc.Pd(idx);
best.Pfa = roc.Pfa(idx);
best.t   = roc.t(idx);
best.e   = roc.e(idx);

end