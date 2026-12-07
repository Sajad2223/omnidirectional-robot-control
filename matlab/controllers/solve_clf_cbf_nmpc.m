function sol = solve_clf_cbf_nmpc(cfg, scenario, z0, uPrev, guess, mode, kIndex)
%SOLVE_CLF_CBF_NMPC Single-shooting CLF-CBF-NMPC with tightened barriers.

if nargin < 6 || isempty(mode)
    mode = 'robust';
end
if nargin < 7 || isempty(kIndex)
    kIndex = 1;
end

p = tomr_params();
N = cfg.N;
nU = 3 * N;
nX = nU + N;

[lb, ub] = decision_bounds(cfg, N);
[A, b] = rate_constraints(cfg, uPrev, N);

if isempty(guess) || numel(guess) ~= nX
    x0 = initial_guess(cfg, scenario, z0, uPrev, p, N);
else
    x0 = min(max(guess(:), lb), ub);
end

obj = @(x) nmpc_cost(x, cfg, scenario, z0, uPrev, p, N);
nonl = @(x) nmpc_constraints(x, cfg, scenario, z0, p, N, mode, kIndex);

hasFmincon = exist('fmincon', 'file') == 2;
if hasFmincon
    options = optimoptions('fmincon', ...
        'Algorithm', 'sqp', ...
        'Display', cfg.solver.display, ...
        'MaxIterations', cfg.solver.maxIterations, ...
        'MaxFunctionEvaluations', 6000, ...
        'ConstraintTolerance', 1.0e-5, ...
        'OptimalityTolerance', 1.0e-4, ...
        'StepTolerance', 1.0e-7);
    try
        [x, fval, exitflag, output] = fmincon(obj, x0, A, b, [], [], lb, ub, nonl, options);
    catch ME
        warning('fmincon failed with "%s"; switching to penalty fallback.', ME.message);
        [x, fval, exitflag, output] = penalty_search(obj, nonl, A, b, lb, ub, x0, cfg);
    end
else
    [x, fval, exitflag, output] = penalty_search(obj, nonl, A, b, lb, ub, x0, cfg);
end

x = min(max(x(:), lb), ub);
[U, delta] = unpack_decision(x, N);
Z = rollout_sequence(z0, U, cfg, p);

sol.x = x;
sol.fval = fval;
sol.exitflag = exitflag;
sol.output = output;
sol.U = U;
sol.delta = delta;
sol.predictedStates = Z;
sol.u0 = U(:,1);
sol.nextGuess = shifted_guess(U, delta);
sol.maxViolation = constraint_violation(x, nonl, A, b, lb, ub);
end

function [lb, ub] = decision_bounds(cfg, N)
lb = [repmat(cfg.input.uMin, N, 1); zeros(N,1)];
ub = [repmat(cfg.input.uMax, N, 1); inf(N,1)];
end

function [A, b] = rate_constraints(cfg, uPrev, N)
nU = 3 * N;
rows = 2 * 3 * N;
A = zeros(rows, nU + N);
b = zeros(rows, 1);
row = 1;
for j = 1:N
    for d = 1:3
        idx = 3*(j-1) + d;
        if j == 1
            A(row, idx) = 1;
            b(row) = cfg.input.duMax(d) + uPrev(d);
            row = row + 1;

            A(row, idx) = -1;
            b(row) = -cfg.input.duMin(d) - uPrev(d);
            row = row + 1;
        else
            idxPrev = 3*(j-2) + d;
            A(row, idx) = 1;
            A(row, idxPrev) = -1;
            b(row) = cfg.input.duMax(d);
            row = row + 1;

            A(row, idx) = -1;
            A(row, idxPrev) = 1;
            b(row) = -cfg.input.duMin(d);
            row = row + 1;
        end
    end
end
end

function x0 = initial_guess(cfg, scenario, z0, uPrev, p, N)
U = zeros(3, N);
z = z0;
uLast = uPrev;
for j = 1:N
    uNom = nominal_tomr_input(z, scenario.goal, cfg, p);
    u = min(max(uNom, uLast + cfg.input.duMin), uLast + cfg.input.duMax);
    u = min(max(u, cfg.input.uMin), cfg.input.uMax);
    U(:,j) = u;
    z = tomr_step(z, u, cfg.Ts, p);
    uLast = u;
end
delta = 0.01 * ones(N,1);
x0 = [U(:); delta];
end

function [U, delta] = unpack_decision(x, N)
U = reshape(x(1:3*N), 3, N);
delta = x(3*N + 1:end);
end

function Z = rollout_sequence(z0, U, cfg, p)
N = size(U, 2);
Z = zeros(6, N + 1);
Z(:,1) = z0;
for j = 1:N
    Z(:,j+1) = tomr_step(Z(:,j), U(:,j), cfg.Ts, p);
end
end

function cost = nmpc_cost(x, cfg, scenario, z0, uPrev, p, N)
[U, delta] = unpack_decision(x, N);
Z = rollout_sequence(z0, U, cfg, p);
cost = 0.0;
uLast = uPrev;
for j = 1:N
    e = state_error(Z(:,j), scenario.goal);
    du = U(:,j) - uLast;
    cost = cost + e.' * cfg.weights.Q * e + ...
        U(:,j).' * cfg.weights.R * U(:,j) + ...
        du.' * cfg.weights.Rd * du + ...
        cfg.weights.slack * delta(j)^2;
    uLast = U(:,j);
end
eN = state_error(Z(:,N+1), scenario.goal);
cost = cost + eN.' * cfg.weights.P * eN + cfg.weights.terminalStop * norm(Z(4:6,N+1))^2;
end

function [c, ceq] = nmpc_constraints(x, cfg, scenario, z0, p, N, mode, kIndex)
[U, delta] = unpack_decision(x, N);
Z = rollout_sequence(z0, U, cfg, p);
ceq = [];
c = [];
t0 = (kIndex - 1) * cfg.Ts;

if ~strcmpi(mode, 'nominal')
    obs0 = obstacles_at_time(scenario, t0, false);
    h0 = robust_barrier_values(z0, obs0, cfg, 0, mode);
    c = [c; -h0];
end

for j = 1:N
    eNow = state_error(Z(:,j), scenario.goal);
    eNext = state_error(Z(:,j+1), scenario.goal);
    VNow = eNow.' * cfg.clf.Q * eNow;
    VNext = eNext.' * cfg.clf.Q * eNext;
    c = [c; VNext - VNow + cfg.clf.alpha * VNow - delta(j)]; %#ok<AGROW>

    if ~strcmpi(mode, 'nominal')
        obsNow = obstacles_at_time(scenario, t0 + (j-1) * cfg.Ts, false);
        obsNext = obstacles_at_time(scenario, t0 + j * cfg.Ts, false);
        hNow = robust_barrier_values(Z(:,j), obsNow, cfg, j-1, mode);
        hNext = robust_barrier_values(Z(:,j+1), obsNext, cfg, j, mode);
        c = [c; (1 - cfg.barrier.alpha) * hNow - hNext; -hNext]; %#ok<AGROW>
    end
end

if cfg.terminal.enabled && ~strcmpi(mode, 'nominal')
    obsN = obstacles_at_time(scenario, t0 + N * cfg.Ts, false);
    hN = robust_barrier_values(Z(:,N+1), obsN, cfg, N, mode);
    c = [c; cfg.terminal.safeMargin - hN; norm(Z(4:5,N+1)) - cfg.terminal.maxSpeed]; %#ok<AGROW>
end
end

function e = state_error(z, zRef)
e = z - zRef;
e(3) = wrap_angle(e(3));
end

function next = shifted_guess(U, delta)
UShift = [U(:,2:end), U(:,end)];
deltaShift = [delta(2:end); delta(end)];
next = [UShift(:); deltaShift];
end

function [x, fval, exitflag, output] = penalty_search(obj, nonl, A, b, lb, ub, x0, cfg)
penalty = @(x) penalty_objective(x, obj, nonl, A, b, lb, ub, cfg);
opts = optimset('Display', 'off', 'MaxIter', 260, 'MaxFunEvals', 9000, ...
    'TolX', 1.0e-4, 'TolFun', 1.0e-4);
[x, fval, exitflag, output] = fminsearch(penalty, x0, opts);
x = min(max(x(:), lb), ub);
if constraint_violation(x, nonl, A, b, lb, ub) > 2.0e-3
    exitflag = 0;
end
end

function val = penalty_objective(x, obj, nonl, A, b, lb, ub, cfg)
x = x(:);
[c, ceq] = nonl(x);
linViol = max(A*x - b, 0);
boundViol = max(lb - x, 0) + max(x - ub, 0);
nonlinViol = max(c, 0);
val = obj(min(max(x, lb), ub)) + cfg.solver.constraintPenalty * ...
    (sum(linViol.^2) + sum(boundViol.^2) + sum(nonlinViol.^2) + sum(ceq.^2));
end

function v = constraint_violation(x, nonl, A, b, lb, ub)
[c, ceq] = nonl(x);
viol = [A*x - b; c; lb - x; x - ub; abs(ceq)];
viol(~isfinite(viol)) = 0;
v = max([0; viol(:)]);
end
