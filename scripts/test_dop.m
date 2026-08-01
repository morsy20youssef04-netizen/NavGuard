% TEST_DOP  Step 3.2 - does DOP actually predict position error?
%
% Three geometries, from well-spread to badly clustered. For each, run
% Monte Carlo fixes with the same ranging error and compare the measured
% position scatter against DOP * sigma.

clear; clc; close all;

cfg = ng_config();
rng(3);
d2r = pi/180;

sigma_ura = 2.0;        % per-satellite ranging error, m
M = 5000;

names = {'Well spread', 'Clustered', 'Four bunched'};

fprintf('  geometry        HDOP     predicted    measured    ratio\n');

for c = 1:3
    switch c
        case 1
            s = sat_constellation(cfg);
            u = s.u_ned;
        case 2
            az = [10 30 50 70 90 110]'*d2r;
            el = [20 25 30 35 40 45]'*d2r;
            u  = [cos(el).*cos(az), cos(el).*sin(az), -sin(el)].';
        case 3
            az = [10 20 30 40]'*d2r;
            el = [60 62 64 66]'*d2r;
            u  = [cos(el).*cos(az), cos(el).*sin(az), -sin(el)].';
    end

    dop = gnss_geometry(u);
    G   = dop.G;
    n   = size(u, 2);

    e = zeros(1, M);
    for k = 1:M
        dr = sigma_ura * randn(n, 1);
        dx = (G.'*G) \ (G.'*dr);
        e(k) = norm(dx(1:2));
    end

    meas = sqrt(mean(e.^2));
    pred = dop.HDOP * sigma_ura;

    fprintf('  %-14s %8.2f  %9.2f m  %9.2f m   %.3f\n', ...
        names{c}, dop.HDOP, pred, meas, meas/pred);
end

% --- Sky plot of the nominal constellation ---------------------------
s   = sat_constellation(cfg);
dop = gnss_geometry(s.u_ned);

figure('Color','w');
polarplot(s.az, 90 - s.el/d2r, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 8);
ax = gca;
ax.ThetaZeroLocation = 'top';
ax.ThetaDir = 'clockwise';
ax.RLim = [0 90];
title(sprintf('Sky plot  -  HDOP %.2f, VDOP %.2f', dop.HDOP, dop.VDOP));

fprintf('\nNominal constellation:\n');
fprintf('  GDOP %.3f  PDOP %.3f  HDOP %.3f  VDOP %.3f  TDOP %.3f\n', ...
    dop.GDOP, dop.PDOP, dop.HDOP, dop.VDOP, dop.TDOP);
fprintf('  PDOP^2 = HDOP^2 + VDOP^2 : %.4f = %.4f\n', ...
    dop.PDOP^2, dop.HDOP^2 + dop.VDOP^2);