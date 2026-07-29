% TEST_OPEN_LOOP  Step 1.3 - fly with fixed commands, no guidance yet.
%
% Holds a constant 20 degree bank. The aircraft should fly a steady circle
% whose radius matches V^2 / (g tan phi).

clear; clc; close all;

cfg = ng_config();
ix  = ng_state_idx();

dt    = cfg.sim.dt;
t_end = 60;
N     = round(t_end/dt) + 1;

% Fixed commands - nothing is steering, we just hold a bank angle
u = struct('phi_cmd', 20*pi/180, 'gam_cmd', 0, 'Va_cmd', cfg.ac.Va_trim);

% Start at the origin, 100 m up, wings level, heading North
x = [0; 0; -cfg.mission.alt0; cfg.ac.Va_trim; 0; 0; 0];

% Preallocate storage
t_log = zeros(1, N);
x_log = zeros(ix.n, N);

for k = 1:N
    t_log(k)    = (k-1)*dt;
    x_log(:, k) = x;

    x = rk4_step(@(xx) uav_derivatives(xx, u, cfg), x, dt);
    x(ix.psi) = wrap_pi(x(ix.psi));
end

north = x_log(ix.pn, :);
east  = x_log(ix.pe, :);
alt   = -x_log(ix.pd, :);
phi   = x_log(ix.phi, :);

figure('Color', 'w');

subplot(1, 3, 1);
plot(east, north, 'b-', 'LineWidth', 1.5); hold on;
plot(east(1), north(1), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)'); title('Ground track');

subplot(1, 3, 2);
plot(t_log, phi*180/pi, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time (s)'); ylabel('\phi (deg)'); title('Bank angle');

subplot(1, 3, 3);
plot(t_log, alt, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time (s)'); ylabel('Altitude (m)'); title('Altitude');

% --- Validation ---
idx    = t_log > 10;                 % skip the roll-in transient
R_meas = (max(east(idx)) - min(east(idx))) / 2;
R_th   = cfg.ac.Va_trim^2 / (cfg.env.g * tan(20*pi/180));

fprintf('Measured radius : %.2f m\n', R_meas);
fprintf('Theory  radius  : %.2f m\n', R_th);
fprintf('Error           : %.3f %%\n', 100*(R_meas - R_th)/R_th);