function validation = run_validation_studies(projectRoot)
%RUN_VALIDATION_STUDIES Monte Carlo and ablation studies for the paper.

if nargin < 1 || isempty(projectRoot)
    projectRoot = fileparts(fileparts(mfilename('fullpath')));
end

add_project_paths(projectRoot);
cfg = default_config(projectRoot);
cfg.simSteps = cfg.validation.simSteps;
cfg.N = cfg.validation.horizon;
cfg.solver.maxIterations = cfg.validation.maxIterations;

fprintf('Running Monte Carlo validation (%d trials, two controllers)...\n', ...
    cfg.validation.monteCarloTrials);

useParallel = isfield(cfg.validation, 'useParallel') && cfg.validation.useParallel;
pool = [];
if useParallel
    pool = start_parallel_pool(cfg);
    useParallel = ~isempty(pool);
end

trialResults = cell(cfg.validation.monteCarloTrials, 1);
if useParallel
    fprintf('Using parallel pool with %d workers.\n', pool.NumWorkers);
    progressQueue = parallel.pool.DataQueue;
    completedTrials = 0;
    afterEach(progressQueue, @(~) report_progress());
    parfor trial = 1:cfg.validation.monteCarloTrials
        trialResults{trial} = run_monte_carlo_trial(cfg, trial);
        send(progressQueue, trial);
    end
else
    fprintf('Parallel pool unavailable; running Monte Carlo serially.\n');
    completedTrials = 0;
    for trial = 1:cfg.validation.monteCarloTrials
        trialResults{trial} = run_monte_carlo_trial(cfg, trial);
        report_progress();
    end
end
mcResults = flatten_trial_results(trialResults);

fprintf('Running deterministic ablation study...\n');
ablations = make_ablations(cfg);
ablResults = {};
scenario = scenario_dynamic_crossing(cfg);
for i = 1:numel(ablations)
    result = rollout_controller(ablations(i).cfg, scenario, ablations(i).mode);
    result.scenarioName = 'dynamic crossing ablation';
    result.modeLabel = ablations(i).label;
    ablResults{i} = result; %#ok<AGROW>
end

write_monte_carlo_table(mcResults, projectRoot);
write_ablation_table(ablResults, projectRoot);
plot_validation_summary(mcResults, ablResults, projectRoot);
terminalCertificate = certify_terminal_set(cfg, projectRoot);

validation.monteCarlo = mcResults;
validation.ablation = ablResults;
validation.terminalCertificate = terminalCertificate;

    function report_progress()
        completedTrials = completedTrials + 1;
        if should_report_progress(cfg, completedTrials)
            fprintf('  Monte Carlo completed %d/%d trials...\n', ...
                completedTrials, cfg.validation.monteCarloTrials);
        end
    end
end

function pool = start_parallel_pool(cfg)
pool = [];
try
    pool = gcp('nocreate');
    if ~isempty(pool)
        return;
    end

    workers = 0;
    if isfield(cfg.validation, 'poolWorkers')
        workers = cfg.validation.poolWorkers;
    end

    if workers > 0
        try
            pool = parpool('Processes', workers);
        catch
            pool = parpool('local', workers);
        end
    else
        try
            pool = parpool('Processes');
        catch
            pool = parpool;
        end
    end
catch ME
    fprintf('Parallel pool unavailable: %s\n', ME.message);
    pool = [];
end
end

function localResults = run_monte_carlo_trial(cfg, trial)
scenario = scenario_randomized_crossing(cfg, trial);
localResults = cell(1, 2);
for modeIndex = 1:2
    if modeIndex == 1
        mode = 'robust';
        label = 'Robust RF-CLF-CBF-NMPC';
        localCfg = cfg;
    else
        mode = 'distance';
        label = 'Distance-CBF-NMPC';
        localCfg = distance_config(cfg);
    end
    result = rollout_controller(localCfg, scenario, mode);
    result.scenarioName = scenario.name;
    result.modeLabel = label;
    result.trial = trial;
    localResults{modeIndex} = result;
end
end

function mcResults = flatten_trial_results(trialResults)
mcResults = cell(1, 2 * numel(trialResults));
row = 1;
for trial = 1:numel(trialResults)
    localResults = trialResults{trial};
    for modeIndex = 1:numel(localResults)
        mcResults{row} = localResults{modeIndex};
        row = row + 1;
    end
end
end

function tf = should_report_progress(cfg, completedTrials)
reportEvery = 10;
if isfield(cfg.validation, 'reportEvery') && cfg.validation.reportEvery > 0
    reportEvery = cfg.validation.reportEvery;
end
tf = completedTrials == 1 || mod(completedTrials, reportEvery) == 0 || ...
    completedTrials == cfg.validation.monteCarloTrials;
end

function cfg = distance_config(cfg)
cfg.barrier.tau = 0.0;
cfg.robust.positionUncertainty = 0.0;
cfg.robust.velocityUncertainty = 0.0;
cfg.robust.modelMargin = 0.0;
cfg.robust.sampleMarginScale = 0.0;
end

function ablations = make_ablations(cfg)
ablations(1).label = 'Full robust';
ablations(1).mode = 'robust';
ablations(1).cfg = cfg;

ablations(2).label = 'No relative-motion term';
ablations(2).mode = 'robust';
ablations(2).cfg = cfg;
ablations(2).cfg.barrier.tau = 0.0;

ablations(3).label = 'No sampled-data margin';
ablations(3).mode = 'robust';
ablations(3).cfg = cfg;
ablations(3).cfg.robust.sampleMarginScale = 0.0;

ablations(4).label = 'No model margin';
ablations(4).mode = 'robust';
ablations(4).cfg = cfg;
ablations(4).cfg.robust.modelMargin = 0.0;

ablations(5).label = 'No terminal test';
ablations(5).mode = 'robust';
ablations(5).cfg = cfg;
ablations(5).cfg.terminal.enabled = false;

ablations(6).label = 'Distance only';
ablations(6).mode = 'distance';
ablations(6).cfg = distance_config(cfg);
end

function write_monte_carlo_table(results, projectRoot)
outFile = fullfile(projectRoot, 'paper', 'monte_carlo_table.tex');
fid = fopen(outFile, 'w');
if fid < 0
    error('Could not open %s for writing.', outFile);
end
cleanup = onCleanup(@() fclose(fid));

labels = unique(cellfun(@(r) r.modeLabel, results, 'UniformOutput', false), 'stable');
trialCount = numel(unique(cellfun(@(r) r.trial, results)));
fprintf(fid, '%% Auto-generated by matlab/utils/run_validation_studies.m\n');
fprintf(fid, '\\begin{table}[t]\n');
fprintf(fid, ['\\caption{Monte Carlo stress test with %d randomized moving-obstacle trials. ', ...
    'The robust controller preserves larger clearance in this sample, but its conservative ', ...
    'margins reduce short-horizon goal-success relative to the distance-only baseline.}\n'], trialCount);
fprintf(fid, '\\label{tab:monte-carlo}\n');
fprintf(fid, '\\centering\n');
fprintf(fid, '\\footnotesize\n');
fprintf(fid, '\\resizebox{\\columnwidth}{!}{%%\n');
fprintf(fid, '\\begin{tabular}{lcccccc}\n');
fprintf(fid, '\\hline\n');
fprintf(fid, 'Controller & Success [\\%%] & Collisions & Backup & $\\min d$ [m] & $\\bar d_{\\min}$ [m] & $\\bar t_s$ [ms] \\\\\n');
fprintf(fid, '\\hline\n');
for i = 1:numel(labels)
    group = results(strcmp(cellfun(@(r) r.modeLabel, results, 'UniformOutput', false), labels{i}));
    successRate = 100 * mean(cellfun(@(r) r.success, group));
    collisions = sum(cellfun(@(r) r.minClearance <= 0, group));
    backups = sum(cellfun(@(r) sum(r.usedBackup), group));
    minClearance = min(cellfun(@(r) r.minClearance, group));
    meanClearance = mean(cellfun(@(r) r.minClearance, group));
    meanSolve = 1000 * mean(cellfun(@(r) r.meanSolveTime, group));
    fprintf(fid, '%s & %.0f & %d & %d & %.3f & %.3f & %.1f \\\\\n', ...
        latex_escape(labels{i}), successRate, collisions, backups, minClearance, meanClearance, meanSolve);
end
fprintf(fid, '\\hline\n');
fprintf(fid, '\\end{tabular}\n');
fprintf(fid, '}%%\n');
fprintf(fid, '\\end{table}\n');
end

function write_ablation_table(results, projectRoot)
outFile = fullfile(projectRoot, 'paper', 'ablation_table.tex');
fid = fopen(outFile, 'w');
if fid < 0
    error('Could not open %s for writing.', outFile);
end
cleanup = onCleanup(@() fclose(fid));

fprintf(fid, '%% Auto-generated by matlab/utils/run_validation_studies.m\n');
fprintf(fid, '\\begin{table}[t]\n');
fprintf(fid, ['\\caption{Ablation study in the dynamic-crossing scenario. Removing margins ', ...
    'generally reduces the clearance reserve, while disabling the terminal test removes ', ...
    'the numerical proxy for the backup-invariance condition.}\n']);
fprintf(fid, '\\label{tab:ablation}\n');
fprintf(fid, '\\centering\n');
fprintf(fid, '\\footnotesize\n');
fprintf(fid, '\\resizebox{\\columnwidth}{!}{%%\n');
fprintf(fid, '\\begin{tabular}{lccccc}\n');
fprintf(fid, '\\hline\n');
fprintf(fid, 'Variant & Success & $d_{\\min}$ [m] & $e_f$ [m] & $\\bar t_s$ [ms] & Backup \\\\\n');
fprintf(fid, '\\hline\n');
for i = 1:numel(results)
    r = results{i};
    successText = 'No';
    if r.success
        successText = 'Yes';
    end
    fprintf(fid, '%s & %s & %.3f & %.3f & %.1f & %d \\\\\n', ...
        latex_escape(r.modeLabel), successText, r.minClearance, r.finalGoalError, ...
        1000*r.meanSolveTime, sum(r.usedBackup));
end
fprintf(fid, '\\hline\n');
fprintf(fid, '\\end{tabular}\n');
fprintf(fid, '}%%\n');
fprintf(fid, '\\end{table}\n');
end

function plot_validation_summary(mcResults, ablResults, projectRoot)
figDir = fullfile(projectRoot, 'paper', 'figures');
if ~exist(figDir, 'dir')
    mkdir(figDir);
end

labels = unique(cellfun(@(r) r.modeLabel, mcResults, 'UniformOutput', false), 'stable');
meanClearance = zeros(1, numel(labels));
minClearance = zeros(1, numel(labels));
for i = 1:numel(labels)
    group = mcResults(strcmp(cellfun(@(r) r.modeLabel, mcResults, 'UniformOutput', false), labels{i}));
    vals = cellfun(@(r) r.minClearance, group);
    meanClearance(i) = mean(vals);
    minClearance(i) = min(vals);
end
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 640 420]);
bar(meanClearance, 0.55); hold on; grid on;
plot(1:numel(labels), minClearance, 'ko-', 'LineWidth', 1.4);
xticks(1:numel(labels));
xticklabels(compact_labels(labels));
ylabel('clearance [m]', 'Interpreter', 'latex');
title(sprintf('Monte Carlo clearance summary (%d trials)', ...
    numel(unique(cellfun(@(r) r.trial, mcResults)))), 'Interpreter', 'latex');
legend('mean $d_{\min}$', 'worst $d_{\min}$', 'Interpreter', 'latex', 'Location', 'best');
style_axes(gca);
export_figure(f, fullfile(figDir, 'monte_carlo_summary.pdf'));
export_figure(f, fullfile(figDir, 'monte_carlo_summary.png'));
close(f);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 720 430]);
vals = cellfun(@(r) r.minClearance, ablResults);
bar(vals, 0.55); grid on;
xticks(1:numel(ablResults));
xticklabels(compact_labels(cellfun(@(r) r.modeLabel, ablResults, 'UniformOutput', false)));
xtickangle(25);
ylabel('minimum clearance [m]', 'Interpreter', 'latex');
title('Dynamic-crossing ablation', 'Interpreter', 'latex');
style_axes(gca);
export_figure(f, fullfile(figDir, 'ablation_summary.pdf'));
export_figure(f, fullfile(figDir, 'ablation_summary.png'));
close(f);
end

function labels = compact_labels(labels)
for i = 1:numel(labels)
    labels{i} = strrep(labels{i}, 'Robust RF-CLF-CBF-NMPC', 'Robust');
    labels{i} = strrep(labels{i}, 'Distance-CBF-NMPC', 'Distance');
    labels{i} = strrep(labels{i}, 'relative-motion', 'rel.-motion');
    labels{i} = strrep(labels{i}, 'sampled-data', 'sample');
end
end

function style_axes(ax)
ax.FontSize = 12;
ax.LineWidth = 0.8;
ax.XLabel.FontSize = 13;
ax.YLabel.FontSize = 13;
ax.Title.FontSize = 12;
end

function export_figure(fig, filename)
try
    exportgraphics(fig, filename, 'ContentType', 'vector');
catch
    saveas(fig, filename);
end
end

function s = latex_escape(s)
s = strrep(s, '_', '\_');
s = strrep(s, '&', '\&');
s = strrep(s, '%', '\%');
end
