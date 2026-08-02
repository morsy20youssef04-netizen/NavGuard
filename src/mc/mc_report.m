function mc_report(R, thr, fname)
% MC_REPORT  Write the verification results to a markdown file.
%
% A campaign that only exists as figures in someone's MATLAB session is not
% a verification result. Writing it out - with the scenario definition, the
% metrics, and the known limits - is what makes it reviewable.

if nargin < 2, thr   = 0.67; end
if nargin < 3, fname = fullfile('results','verification_report.md'); end

M = mc_metrics(R, thr, 3.0, 30);
a = [R.attacked];

fid = fopen(fname, 'w');

fprintf(fid, '# NavGuard Verification Report\n\n');
fprintf(fid, 'Generated %s\n\n', datestr(now, 'yyyy-mm-dd HH:MM'));

fprintf(fid, '## Campaign\n\n');
fprintf(fid, '- Trials: %d attacked, %d clean\n', sum(a), sum(~a));
fprintf(fid, '- Attack onset: uniform 120-180 s\n');
fprintf(fid, '- Jamming: 6-12 dB C/N0 reduction\n');
fprintf(fid, '- Replay: 1-5 s delay\n');
fprintf(fid, '- Spoofing: 0.5-3.0 m/s pull-off, uniform random direction\n');
fprintf(fid, '- Alarm threshold: %.2f, 3 s dwell, 30 s priming\n\n', thr);

fprintf(fid, '## Headline results\n\n');
fprintf(fid, '| Metric | Value |\n|---|---|\n');
fprintf(fid, '| Detection rate | %.3f |\n', M.Pd);
fprintf(fid, '| False alarm rate | %.3f |\n', M.Pfa);
fprintf(fid, '| Median time to detect | %.1f s |\n', M.t_med);
fprintf(fid, '| Median error at detection | %.1f m |\n\n', M.e_med);

fprintf(fid, '## By attack type\n\n');
fprintf(fid, '| Type | n | Pd | Median t_detect | Median error |\n|---|---|---|---|---|\n');
types = {'jam','replay','spoof'};
for j = 1:3
    sel = strcmp({R.type}, types{j}) & a;
    td  = M.t_detect(sel);  ed = M.err_detect(sel);
    fprintf(fid, '| %s | %d | %.3f | %.1f s | %.1f m |\n', ...
        types{j}, sum(sel), mean(M.detected(sel)), ...
        median(td(~isnan(td))), median(ed(~isnan(ed))));
end

fprintf(fid, '\n## Known limits\n\n');
fprintf(fid, '- Spoofing misses concentrate below 1 m/s pull-off. At 0.5 m/s the\n');
fprintf(fid, '  injected error grows 0.1 m between fixes against 2-6 m of ranging\n');
fprintf(fid, '  noise, which is below the detectable floor for this window length.\n');
fprintf(fid, '- Jamming detection time is flat across strength, because the\n');
fprintf(fid, '  signal-quality detector is dominated by satellite-count loss - a\n');
fprintf(fid, '  threshold effect. Latency is set by the fusion time constant.\n');
fprintf(fid, '- No wind or multipath. Both would raise the false alarm rate of the\n');
fprintf(fid, '  IMU-versus-GNSS consistency detector.\n');
fprintf(fid, '- Attacks are non-adaptive. A spoofer that varied its rate to stay\n');
fprintf(fid, '  below the threshold is not modelled.\n');

fclose(fid);
fprintf('Report written to %s\n', fname);