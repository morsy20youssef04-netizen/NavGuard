% TEST_LEASTSQ  Step 3.4 - position fix accuracy and the RAIM statistic.

clear; clc; close all;

cfg = ng_config();
rng(21);

p_true = [300; -150; -120];
gnss   = gnss_init(cfg);

[m, gnss] = gnss_measure(p_true, gnss, cfg);
f = gnss_leastsq(m, [], cfg);

fprintf('SINGLE FIX\n');
fprintf('  satellites used : %d  (converged in %d iterations)\n', f.n_used, f.iters);
fprintf('  true            : [%8.2f %8.2f %8.2f]\n', p_true);
fprintf('  estimated       : [%8.2f %8.2f %8.2f]\n', f.p);
fprintf('  horizontal error: %.2f m\n', norm(f.p(1:2) - p_true(1:2)));
fprintf('  vertical error  : %.2f m\n', abs(f.p(3) - p_true(3)));
fprintf('  clock: true %.2f m, estimated %.2f m, error %.3f m\n', ...
    m.b_clk, f.b, f.b - m.b_clk);

% --- Monte Carlo -------------------------------------------------------
M = 3000;
EH = zeros(1,M); EV = zeros(1,M); SSR = zeros(1,M);

gg = gnss_init(cfg);
for k = 1:M
    [mm, gg] = gnss_measure(p_true, gg, cfg);
    ff = gnss_leastsq(mm, [], cfg);
    EH(k)  = norm(ff.p(1:2) - p_true(1:2));
    EV(k)  = ff.p(3) - p_true(3);
    SSR(k) = ff.ssr;
end

sr = mean(m.sigma);
fprintf('\nMONTE CARLO, %d fixes\n', M);
fprintf('  horizontal RMS : %5.2f m   (HDOP*sigma = %.2f)\n', sqrt(mean(EH.^2)), f.dop.HDOP*sr);
fprintf('  vertical   RMS : %5.2f m   (VDOP*sigma = %.2f)\n', std(EV), f.dop.VDOP*sr);

fprintf('\nRAIM STATISTIC, %d degrees of freedom\n', f.dof);
fprintf('  mean %.3f (expect %d),  variance %.3f (expect %d)\n', ...
    mean(SSR), f.dof, var(SSR), 2*f.dof);

figure('Color','w');

subplot(1,2,1);
plot(EH.*cos(2*pi*(1:M)/M), EH.*sin(2*pi*(1:M)/M), '.', 'MarkerSize', 3);
axis equal; grid on;
xlabel('East error (m)'); ylabel('North error (m)'); title('Horizontal scatter');

subplot(1,2,2);
histogram(SSR, 40, 'Normalization', 'pdf'); hold on;
xg = linspace(0, max(SSR), 200);
k  = f.dof;
pdf = xg.^(k/2-1) .* exp(-xg/2) / (2^(k/2) * gamma(k/2));
plot(xg, pdf, 'r-', 'LineWidth', 2); grid on;
xlabel('SSR'); ylabel('density');
title(sprintf('RAIM statistic vs chi^2_{%d}', k));
legend({'measured', 'theory'});