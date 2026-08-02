% TEST_FUSION  Steps 5.7-5.8 - detection performance across all attacks.

clear; clc; close all;

types = {'none', 'jam', 'replay', 'spoof'};
L = cell(1,4);

fprintf('%-8s  %8s  %10s  %12s\n', 'attack', 'alarm', 't_detect', 'err@detect');

for j = 1:4
    cfg = ng_config();
    cfg.sim.t_end   = 300;
    cfg.attack.type = types{j};
    rng(5);
    L{j} = run_navguard_nav(cfg);

    ka = find(L{j}.alarm, 1);
    if isempty(ka)
        fprintf('%-8s  %8s  %10s  %12s\n', types{j}, 'no', '-', '-');
    else
        fprintf('%-8s  %8s  %8.1f s  %10.1f m\n', types{j}, 'YES', ...
            L{j}.t(ka) - cfg.attack.t_start, L{j}.nav_err(ka));
    end
end

figure('Color','w');
for j = 1:4
    subplot(2,2,j);
    ok = ~isnan(L{j}.conf);
    plot(L{j}.t(ok), L{j}.conf(ok), 'b-', 'LineWidth', 1.3); hold on;
    plot([0 300], [0.42 0.42], 'r--', 'LineWidth', 1.1);
    plot([0 300], [0.25 0.25], 'g--', 'LineWidth', 1.1);
    plot([150 150], [0 1], 'k:', 'LineWidth', 1.4);
    ka = find(L{j}.alarm, 1);
    if ~isempty(ka)
        plot(L{j}.t(ka), L{j}.conf(ka), 'ro', 'MarkerSize', 9, 'LineWidth', 1.5);
    end
    ylim([0 1]); grid on;
    xlabel('Time (s)'); ylabel('confidence');
    title(types{j});
    if j == 1
        legend({'confidence','raise','clear','attack start'}, 'FontSize', 7);
    end
end