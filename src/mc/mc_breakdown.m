function mc_breakdown(R, thr, dwell, prime)
% MC_BREAKDOWN  Detection performance by attack type and strength.
%
% An overall detection rate hides the shape of the failure. Three attacks
% with completely different signatures will detect at completely different
% rates, and within each type the weak end of the randomisation is where
% the misses concentrate. That is the detector's sensitivity limit, and
% knowing where it sits is more useful than the average.

if nargin < 2, thr   = 0.67; end
if nargin < 3, dwell = 3.0;  end
if nargin < 4, prime = 30;   end

M = mc_metrics(R, thr, dwell, prime);

types = {'jam', 'replay', 'spoof'};
units = {'dB',  's',      'm/s'};

fprintf('\nBY ATTACK TYPE  (threshold %.2f)\n', thr);
fprintf('  type      n     Pd     median t_det   median err\n');

for j = 1:3
    sel = strcmp({R.type}, types{j}) & [R.attacked];
    d   = M.detected(sel);
    td  = M.t_detect(sel);
    ed  = M.err_detect(sel);
    fprintf('  %-8s %4d  %.3f  %10.1f s  %9.1f m\n', ...
        types{j}, sum(sel), mean(d), ...
        median(td(~isnan(td))), median(ed(~isnan(ed))));
end

fprintf('\nBY ATTACK STRENGTH\n');

figure('Color','w');

for j = 1:3
    sel = find(strcmp({R.type}, types{j}) & [R.attacked]);
    s   = [R(sel).strength];
    d   = M.detected(sel);

    % Split into strength quartiles: where do the misses live?
    q = quantile(s, [0 0.25 0.5 0.75 1]);
    fprintf('  %s (%s):\n', types{j}, units{j});
    for b = 1:4
        in = s >= q(b) & s <= q(b+1);
        fprintf('    %5.2f - %5.2f : Pd %.3f  (n=%d)\n', ...
            q(b), q(b+1), mean(d(in)), sum(in));
    end

    subplot(2,3,j);
    plot(s(d),  ones(1,sum(d)),  'go', 'MarkerFaceColor','g'); hold on;
    plot(s(~d), zeros(1,sum(~d)), 'rx', 'LineWidth', 1.5);
    ylim([-0.3 1.3]); grid on;
    xlabel(sprintf('%s (%s)', types{j}, units{j}));
    set(gca, 'YTick', [0 1], 'YTickLabel', {'missed','detected'});
    title(types{j});

    subplot(2,3,j+3);
    td = M.t_detect(sel);
    plot(s(d), td(d), 'bo', 'MarkerFaceColor','b'); grid on;
    xlabel(sprintf('%s (%s)', types{j}, units{j}));
    ylabel('time to detect (s)');
end

fprintf('\nOVERALL: Pd %.3f  Pfa %.3f  median t_det %.1f s  median err %.1f m\n', ...
    M.Pd, M.Pfa, M.t_med, M.e_med);