% TEST_GNSS  Step 3.3 - pseudorange structure and noise scaling.
%
% Two things to see:
%   1. every satellite shows the same clock bias
%   2. ranging noise scales with elevation through C/N0

clear; clc; close all;

cfg = ng_config();
rng(11);

p    = [0; 0; -100];
gnss = gnss_init(cfg);

fprintf('Receiver clock bias: %.2f m  (%.3f microseconds)\n\n', ...
    gnss.b_clk, gnss.b_clk/cfg.env.c*1e6);

[m, gnss] = gnss_measure(p, gnss, cfg);

fprintf(' sat  el(deg)  C/N0   sigma(m)   rho - true range (m)\n');
for i = 1:m.n
    tr = norm(gnss.sats.pos_ned(:,i) - p);
    fprintf(' %3d  %7.1f  %5.1f  %8.2f  %18.1f\n', ...
        i, m.el(i)*180/pi, m.cn0(i), m.sigma(i), m.rho(i) - tr);
end

fprintf('\nEvery satellite is offset by the same amount: the clock bias.\n');

% --- Noise statistics over many epochs --------------------------------
M  = 4000;
gg = gnss_init(cfg);
gg.b_clk = 0;  gg.d_clk = 0;  gg.sig_rw = 0;    % freeze the clock

E = zeros(m.n, M);
for k = 1:M
    [mm, gg] = gnss_measure(p, gg, cfg);
    tr = sqrt(sum((gg.sats.pos_ned - p).^2, 1)).';
    E(:,k) = mm.rho - tr;
end

fprintf('\nRanging noise over %d epochs:\n', M);
fprintf(' sat   el(deg)   spec sigma   measured   ratio\n');
for i = 1:m.n
    fprintf(' %3d   %7.1f   %10.2f   %8.2f   %.3f\n', ...
        i, m.el(i)*180/pi, m.sigma(i), std(E(i,:)), std(E(i,:))/m.sigma(i));
end

figure('Color','w');
subplot(1,2,1);
plot(m.el*180/pi, m.cn0, 'bo-', 'LineWidth', 1.4, 'MarkerFaceColor','b'); grid on;
xlabel('Elevation (deg)'); ylabel('C/N_0 (dB-Hz)'); title('Signal quality vs elevation');

subplot(1,2,2);
plot(m.el*180/pi, m.sigma, 'ro-', 'LineWidth', 1.4, 'MarkerFaceColor','r'); grid on;
xlabel('Elevation (deg)'); ylabel('\sigma_{range} (m)'); title('Ranging noise vs elevation');