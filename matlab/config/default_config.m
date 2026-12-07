function cfg = default_config(projectRoot)
%DEFAULT_CONFIG Central numerical settings for the reproducible examples.

if nargin < 1
    projectRoot = pwd;
end

cfg.projectRoot = projectRoot;
cfg.Ts = 0.12;
cfg.N = 8;
cfg.simSteps = 38;
cfg.goalTolerance = 0.08;
cfg.randomSeed = 7;

cfg.input.uMin = -ones(3,1);
cfg.input.uMax =  ones(3,1);
cfg.input.duMin = -0.32 * ones(3,1);
cfg.input.duMax =  0.32 * ones(3,1);

cfg.weights.Q = diag([14, 14, 0.4, 0.8, 0.8, 0.2]);
cfg.weights.P = diag([35, 35, 1.0, 1.5, 1.5, 0.3]);
cfg.weights.R = 0.045 * eye(3);
cfg.weights.Rd = 0.18 * eye(3);
cfg.weights.slack = 2.0e4;
cfg.weights.terminalStop = 0.2;

cfg.clf.Q = diag([6, 6, 0.15, 0.35, 0.35, 0.08]);
cfg.clf.alpha = 0.12;

cfg.barrier.alpha = 0.32;
cfg.barrier.tau = 0.34;
cfg.barrier.distanceMargin = 0.06;
cfg.barrier.distEps = 1.0e-6;

cfg.robot.radius = 0.18;
cfg.robot.maxSpeedForMargin = 1.35;

cfg.robust.positionUncertainty = 0.025;
cfg.robust.velocityUncertainty = 0.055;
cfg.robust.modelMargin = 0.018;
cfg.robust.sampleMarginScale = 1.0;

cfg.terminal.enabled = true;
cfg.terminal.safeMargin = 0.01;
cfg.terminal.maxSpeed = 1.80;

cfg.solver.maxIterations = 70;
cfg.solver.display = 'none';
cfg.solver.constraintPenalty = 8.0e5;
cfg.solver.costPenalty = 1.0e3;

cfg.output.figureDir = fullfile(projectRoot, 'paper', 'figures');
cfg.output.tableFile = fullfile(projectRoot, 'paper', 'results_table.tex');

cfg.validation.enabled = true;
cfg.validation.seed = 23;
cfg.validation.monteCarloTrials = 200;
cfg.validation.useParallel = true;
cfg.validation.poolWorkers = 0;
cfg.validation.reportEvery = 10;
cfg.validation.simSteps = 30;
cfg.validation.horizon = 7;
cfg.validation.maxIterations = 55;

cfg.certification.speedGrid = 0:0.05:0.55;
cfg.certification.yawRateGrid = [-0.35, 0, 0.35];
cfg.certification.directions = 12;
cfg.certification.maxSteps = 26;
cfg.certification.stopSpeed = 0.035;
cfg.certification.stopYawRate = 0.06;
cfg.certification.obstacleSpeedBound = 0.35;
end
