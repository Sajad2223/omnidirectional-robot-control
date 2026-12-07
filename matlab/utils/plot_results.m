function plot_results(results, cfg, projectRoot)
%PLOT_RESULTS Generate paper figures from simulation logs.

if nargin < 3
    projectRoot = cfg.projectRoot;
end
if ~iscell(results)
    results = num2cell(results);
end
figDir = fullfile(projectRoot, 'paper', 'figures');
if ~exist(figDir, 'dir')
    mkdir(figDir);
end

scenarioNames = unique(cellfun(@(r) r.scenarioName, results, 'UniformOutput', false), 'stable');
colors = lines(4);

for s = 1:numel(scenarioNames)
    name = scenarioNames{s};
    idx = find(cellfun(@(r) strcmp(r.scenarioName, name), results));
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 760 540]);
    hold on; grid on; axis equal;
    xlabel('$x$ [m]', 'Interpreter', 'latex');
    ylabel('$y$ [m]', 'Interpreter', 'latex');
    title(strrep(name, '-', ' '), 'Interpreter', 'latex');

    scenario = results{idx(1)}.scenario;
    plot(scenario.z0(1), scenario.z0(2), 'ko', 'MarkerFaceColor', 'k', 'DisplayName', 'start');
    plot(scenario.goal(1), scenario.goal(2), 'kp', 'MarkerFaceColor', [0.1 0.7 0.1], ...
        'MarkerSize', 12, 'DisplayName', 'goal');

    tGrid = (0:scenario.steps) * cfg.Ts;
    for oi = 1:numel(scenario.obstacles)
        obsPath = zeros(2, numel(tGrid));
        for kk = 1:numel(tGrid)
            obs = obstacles_at_time(scenario, tGrid(kk), true);
            obsPath(:,kk) = obs(oi).position;
        end
        plot(obsPath(1,:), obsPath(2,:), ':', 'Color', [0.35 0.35 0.35], ...
            'HandleVisibility', 'off');
        draw_circle(obsPath(:,1), scenario.obstacles(oi).radius + cfg.robot.radius, ...
            [0.70 0.70 0.70], 0.22);
    end

    for ii = 1:numel(idx)
        r = results{idx(ii)};
        plot(r.Z(1,:), r.Z(2,:), 'LineWidth', 2.0, 'Color', colors(ii,:), ...
            'DisplayName', r.modeLabel);
    end
    style_axes(gca);
    lgd = legend('Location', 'best');
    lgd.FontSize = 8;
    export_figure(f, fullfile(figDir, sprintf('trajectory_%s.pdf', name)));
    export_figure(f, fullfile(figDir, sprintf('trajectory_%s.png', name)));
    close(f);
end

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 760 430]);
tiledlayout(1,2, 'TileSpacing', 'compact', 'Padding', 'compact');
for s = 1:numel(scenarioNames)
    nexttile; hold on; grid on;
    idx = find(cellfun(@(r) strcmp(r.scenarioName, scenarioNames{s}), results));
    for ii = 1:numel(idx)
        r = results{idx(ii)};
        t = (0:size(r.clearance,2)-1) * cfg.Ts;
        plot(t, min(r.clearance, [], 1), 'LineWidth', 1.8, 'Color', colors(ii,:), ...
            'DisplayName', r.modeLabel);
    end
    yline(0, 'k--', 'HandleVisibility', 'off');
    xlabel('time [s]', 'Interpreter', 'latex');
    ylabel('minimum clearance [m]', 'Interpreter', 'latex');
    title(strrep(scenarioNames{s}, '-', ' '), 'Interpreter', 'latex');
        style_axes(gca);
        lgd = legend('Location', 'best');
        lgd.FontSize = 8;
    end
export_figure(f, fullfile(figDir, 'clearance_history.pdf'));
export_figure(f, fullfile(figDir, 'clearance_history.png'));
close(f);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 760 430]);
tiledlayout(1,2, 'TileSpacing', 'compact', 'Padding', 'compact');
for s = 1:numel(scenarioNames)
    nexttile; hold on; grid on;
    idx = find(cellfun(@(r) strcmp(r.scenarioName, scenarioNames{s}), results));
    labels = cellfun(@(r) r.modeLabel, results(idx), 'UniformOutput', false);
    mins = cellfun(@(r) r.minClearance, results(idx));
    times = 1000 * cellfun(@(r) r.meanSolveTime, results(idx));
    yyaxis left;
    bar(1:numel(idx), mins, 0.42, 'FaceAlpha', 0.75);
    ylabel('min. clearance [m]', 'Interpreter', 'latex');
    yyaxis right;
    plot(1:numel(idx), times, 'ko-', 'LineWidth', 1.6);
    ylabel('mean solve time [ms]', 'Interpreter', 'latex');
    xticks(1:numel(idx));
    xticklabels(compact_labels(labels));
    title(strrep(scenarioNames{s}, '-', ' '), 'Interpreter', 'latex');
    style_axes(gca);
end
export_figure(f, fullfile(figDir, 'benchmark_summary.pdf'));
export_figure(f, fullfile(figDir, 'benchmark_summary.png'));
close(f);

dynIdx = find(cellfun(@(r) strcmp(r.scenarioName, 'dynamic-crossing') && strcmp(r.mode, 'robust'), results), 1);
if ~isempty(dynIdx)
    r = results{dynIdx};
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 760 500]);
    t = (0:size(r.U,2)-1) * cfg.Ts;
    plot(t, r.U.', 'LineWidth', 1.6);
    grid on;
    xlabel('time [s]', 'Interpreter', 'latex');
    ylabel('normalized wheel voltage', 'Interpreter', 'latex');
    style_axes(gca);
    lgd = legend('$u_1$', '$u_2$', '$u_3$', 'Interpreter', 'latex', 'Location', 'best');
    lgd.FontSize = 8;
    export_figure(f, fullfile(figDir, 'robust_controls_dynamic.pdf'));
    export_figure(f, fullfile(figDir, 'robust_controls_dynamic.png'));
    close(f);
end
end

function style_axes(ax)
ax.FontSize = 12;
ax.LineWidth = 0.8;
ax.XLabel.FontSize = 13;
ax.YLabel.FontSize = 13;
ax.Title.FontSize = 12;
end

function draw_circle(center, radius, color, alphaValue)
theta = linspace(0, 2*pi, 80);
x = center(1) + radius * cos(theta);
y = center(2) + radius * sin(theta);
patch(x, y, color, 'EdgeColor', color, 'FaceAlpha', alphaValue, ...
    'HandleVisibility', 'off');
end

function export_figure(fig, filename)
try
    exportgraphics(fig, filename, 'ContentType', 'vector');
catch
    saveas(fig, filename);
end
end

function labels = compact_labels(labels)
for i = 1:numel(labels)
    labels{i} = strrep(labels{i}, 'Robust RF-CLF-CBF-NMPC', 'Robust');
    labels{i} = strrep(labels{i}, 'Distance-CBF-NMPC', 'Distance');
end
end
