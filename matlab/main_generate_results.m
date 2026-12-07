function main_generate_results(projectRoot)
%MAIN_GENERATE_RESULTS Run deterministic examples and write paper assets.

if nargin < 1 || isempty(projectRoot)
    projectRoot = fileparts(fileparts(mfilename('fullpath')));
end

add_project_paths(projectRoot);
cfg = default_config(projectRoot);

fprintf('Running robust CLF-CBF-NMPC examples...\n');
drawioWheelLayout = fullfile(cfg.output.figureDir, 'wheel_layout.drawio');
if ~isfile(drawioWheelLayout)
    plot_wheel_layout(cfg.output.figureDir);
end

scenarios = {@scenario_dynamic_crossing, @scenario_static_clutter};
scenarioNames = {'dynamic-crossing', 'static-clutter'};
modes = {'robust', 'distance'};
modeLabels = {'Robust RF-CLF-CBF-NMPC', 'Distance-CBF-NMPC'};

allResults = {};
row = 1;
for s = 1:numel(scenarios)
    scenario = scenarios{s}(cfg);
    for m = 1:numel(modes)
        localCfg = cfg;
        if strcmp(modes{m}, 'distance')
            localCfg.barrier.tau = 0.0;
            localCfg.robust.positionUncertainty = 0.0;
            localCfg.robust.velocityUncertainty = 0.0;
            localCfg.robust.modelMargin = 0.0;
            localCfg.robust.sampleMarginScale = 0.0;
        end
        result = rollout_controller(localCfg, scenario, modes{m});
        result.scenarioName = scenarioNames{s};
        result.modeLabel = modeLabels{m};
        result = canonicalize_result(result);
        allResults{row} = result; %#ok<AGROW>
        row = row + 1;
    end
end

plot_results(allResults, cfg, projectRoot);
write_results_table(allResults, projectRoot);
if cfg.validation.enabled
    run_validation_studies(projectRoot);
end

fprintf('Done. Figures: %s\n', fullfile(projectRoot, 'paper', 'figures'));
fprintf('Table: %s\n', fullfile(projectRoot, 'paper', 'results_table.tex'));
end

function result = canonicalize_result(result)
%CANONICALIZE_RESULT Keep field ordering deterministic for saved outputs.
result.scenario.obstacles = orderfields(result.scenario.obstacles);
result.scenario = orderfields(result.scenario);
result = orderfields(result);
end
