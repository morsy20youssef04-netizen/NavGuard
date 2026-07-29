% TEST_L1  Step 1.5 - capture a straight path from an offset start.
%
% The path runs due North from (0,0) to (2000,0). The aircraft starts
% 200 m East of it, heading North, and has to turn in and settle on it.

clear; clc; close all;

cfg = ng_config();
ix  = ng_state_idx();

A = [0; 0];
B = [2000; 0];

dt = cfg.sim.dt;
N  = round(60/dt) + 1;

x = [0; 200; -100; cfg.ac.Va_trim; 0; 0; 0];

t_log  = zeros(1, N);
x_log  = zeros(ix.n, N);
xt_log = zeros(1, N);
pc_log = zeros(1, N);

for k = 1:N
    pos = [x(ix.pn); x(ix.pe)];
    [phi_cmd, xtrack] = l1_guidance(pos, x(ix.psi), x(ix.Va), A, B, cfg);

    u = struct('phi_cmd', phi_cmd, 'gam_cmd', 0, 'Va_cmd', cfg.ac.Va_trim);

    t_log(k)   = (k-1)*dt;
    x_log(:,k) = x;
    xt_log(k)  = xtrack;
    pc_log(k)  = phi_cmd;

    x = rk4_step(@(xx) uav_derivatives(xx, u, cfg), x, dt);
    x(ix.psi) = wrap_pi(x(ix.psi));
end

north = x_log(ix.pn, :);
east  = x_log(ix.pe, :);
phi   = x_log(ix.phi, :);

figure('Color', 'w');

subplot(1, 3, 1);
plot([A(2) B(2)], [A(1) B(1)], 'k--', 'LineWidth', 1.2); hold on;
plot(east, north, 'b-', 'LineWidth', 1.5);
plot(east(1), north(1), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)'); title('Path capture');
legend({'Desired path', 'Aircraft'}, 'Location', 'best');

subplot(1, 3, 2);
plot(t_log, xt_log, 'b-', 'LineWidth', 1.5); hold on;
plot(t_log, zeros(size(t_log)), 'k:'); grid on;
xlabel('Time (s)'); ylabel('Cross-track (m)'); title('Cross-track error');

subplot(1, 3, 3);
plot(t_log, pc_log*180/pi, 'r--', 'LineWidth', 1.2); hold on;
plot(t_log, phi*180/pi, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time (s)'); ylabel('\phi (deg)'); title('Bank: command vs actual');
legend({'Command', 'Actual'}, 'Location', 'best');

fprintf('Start cross-track : %.1f m\n', xt_log(1));
fprintf('Final cross-track : %.4f m\n', xt_log(end));
fprintf('Settled |error|   : %.4f m\n', max(abs(xt_log(end-2000:end))));