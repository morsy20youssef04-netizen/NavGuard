% CROSSVERIFY_STAGE2  Compare the Simulink plant against the .m implementation.
%
% Both run the same mission with the same solver (ode4), the same step size,
% and the same guidance code. The only difference is how the aircraft
% dynamics are expressed: 37 Simulink blocks versus uav_derivatives.m.
%
% Any disagreement beyond floating-point noise means the two implementations
% are not the same system.

clear; clc; close all;

cfg = ng_config();
ix  = ng_state_idx();

% --- Run the .m implementation ---------------------------------------
fprintf('Running the .m implementation...\n');
tic;
log = run_navguard(cfg);
t_m = toc;
fprintf('  done in %.1f s\n', t_m);

% --- Run the Simulink model ------------------------------------------
% Mission state lives in a persistent variable inside navguard_step, so it
% has to be cleared or this run continues where the last one stopped.
fprintf('Running the Simulink model...\n');
clear navguard_step
tic;
out = sim('navguard_plant');
t_s = toc;
fprintf('  done in %.1f s\n', t_s);

x_slx = out.x_slx.';        % transpose: Simulink logs rows as time steps,
% run_navguard stores columns as time steps
x_m   = log.x;

% --- Compare ----------------------------------------------------------
if size(x_slx, 2) ~= size(x_m, 2)
    error('Sample counts differ: %d vs %d', size(x_slx,2), size(x_m,2));
end

err = abs(x_slx - x_m);

names = {'pn', 'pe', 'pd', 'Va', 'psi', 'gam', 'phi'};
units = {'m', 'm', 'm', 'm/s', 'rad', 'rad', 'rad'};

fprintf('\n--- Maximum absolute difference per state ---\n');
for i = 1:7
    fprintf('  %-4s  %.4e %s\n', names{i}, max(err(i,:)), units{i});
end

pos_err = sqrt(sum(err(1:3,:).^2, 1));
fprintf('\nPeak 3-D position difference : %.4e m\n', max(pos_err));
fprintf('Final 3-D position difference: %.4e m\n', pos_err(end));

% --- Figure ------------------------------------------------------------
figure('Color', 'w');

subplot(1, 2, 1);
plot(log.east, log.north, 'b-', 'LineWidth', 2); hold on;
plot(x_slx(ix.pe,:), x_slx(ix.pn,:), 'r--', 'LineWidth', 1.2);
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)');
title('Ground track: both implementations');
legend({'MATLAB', 'Simulink'}, 'Location', 'best');

subplot(1, 2, 2);
semilogy(log.t, max(pos_err, 1e-18), 'b-', 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('|difference| (m)');
title('Position difference over time');