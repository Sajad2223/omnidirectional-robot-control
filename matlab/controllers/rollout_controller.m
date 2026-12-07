function result = rollout_controller(cfg, scenario, mode)
%ROLLOUT_CONTROLLER Simulate one controller mode in one scenario.

if nargin < 3
    mode = 'robust';
end

p = tomr_params();
K = scenario.steps;
z = scenario.z0;
uPrev = zeros(3,1);
guess = [];

Z = zeros(6, K + 1);
U = zeros(3, K);
clearance = nan(numel(scenario.obstacles), K + 1);
solveTime = zeros(1, K);
exitFlag = zeros(1, K);
maxViolation = zeros(1, K);
usedBackup = false(1, K);

Z(:,1) = z;
clearance(:,1) = actual_clearance_values(z, obstacles_at_time(scenario, 0, true), cfg);

for k = 1:K
    timer = tic;
    sol = solve_clf_cbf_nmpc(cfg, scenario, z, uPrev, guess, mode, k);
    solveTime(k) = toc(timer);

    useBackup = sol.exitflag <= 0 || sol.maxViolation > 2.0e-3 || any(~isfinite(sol.u0));
    if useBackup
        u = backup_controller(z, uPrev, cfg, p);
        guess = [];
    else
        u = sol.u0;
        guess = sol.nextGuess;
    end

    z = tomr_step(z, u, cfg.Ts, p);
    uPrev = u;

    Z(:,k+1) = z;
    U(:,k) = u;
    t = k * cfg.Ts;
    clearance(:,k+1) = actual_clearance_values(z, obstacles_at_time(scenario, t, true), cfg);
    exitFlag(k) = sol.exitflag;
    maxViolation(k) = sol.maxViolation;
    usedBackup(k) = useBackup;
end

goalError = vecnorm(Z(1:2,:) - scenario.goal(1:2), 2, 1);
success = min(goalError(max(1,end-8):end)) < cfg.goalTolerance && min(clearance(:)) > 0;

result.mode = mode;
result.scenario = scenario;
result.Z = Z;
result.U = U;
result.clearance = clearance;
result.solveTime = solveTime;
result.exitFlag = exitFlag;
result.maxViolation = maxViolation;
result.usedBackup = usedBackup;
result.success = success;
result.minClearance = min(clearance(:));
result.meanSolveTime = mean(solveTime);
result.maxSolveTime = max(solveTime);
result.finalGoalError = norm(Z(1:2,end) - scenario.goal(1:2));
result.pathLength = sum(vecnorm(diff(Z(1:2,:),1,2), 2, 1));
result.controlEnergy = sum(sum(U.^2, 1)) * cfg.Ts;
end

