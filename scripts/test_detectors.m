% TEST_DETECTORS  Steps 5.1-5.6 - all five detectors against all attacks.

clear; clc; close all;

types = {'none', 'jam', 'replay', 'spoof'};
names = {'cn0', 'clock', 'raim', 'nis', 'drift'};

fprintf('%-8s %8s %8s %8s %8s %8s   nav err\n', 'attack', names{:});

L = cell(1,4);
for j = 1:4
    cfg = ng_config();
    cfg.sim.t_end   = 250;
    cfg.attack.type = types{j};
    rng(5);
    L{j} = run_navguard_nav(cfg);

    a = L{j}.atk_active & ~isnan(L{j}.det_score(1,:));
    if j == 1
        a = ~isnan(L{j}.det_score(1,:)) & L{j}.t > 150;
    end

    m = zeros(1,5);
    for i = 1:5
        m(i) = mean(L{j}.det_score(i,a));
    end
    fprintf('%-8s %8.3f %8.3f %8.3f %8.3f %8.3f   %7.1f m\n', ...
        types{j}, m, L{j}.nav_err(end));
end

figure('Color','w');
for j = 1:4
    subplot(2,2,j);
    t = L{j}.t;
    ok = ~isnan(L{j}.det_score(1,:));
    plot(t(ok), L{j}.det_score(:,ok).', 'LineWidth', 1.1); hold on;
    plot([150 150], [0 1], 'k:', 'LineWidth', 1.5);
    ylim([0 1.05]); grid on;
    xlabel('Time (s)'); ylabel('score');
    title(types{j});
    if j == 1
        legend(names, 'Location', 'best', 'FontSize', 7);
    end
end