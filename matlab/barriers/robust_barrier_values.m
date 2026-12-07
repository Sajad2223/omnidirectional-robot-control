function h = robust_barrier_values(z, obs, cfg, predStep, mode)
%ROBUST_BARRIER_VALUES Tightened moving-obstacle barrier values.

if nargin < 5
    mode = 'robust';
end

pos = z(1:2);
vel = world_velocity(z);
h = zeros(numel(obs), 1);

for i = 1:numel(obs)
    rel = pos - obs(i).position;
    dist = sqrt(rel.' * rel + cfg.barrier.distEps^2);
    relVel = vel - obs(i).velocity;
    closingDen = max(dist, cfg.barrier.distEps);
    closing = max(0.0, -(rel.' * relVel) / closingDen);

    dSafe = cfg.robot.radius + obs(i).radius + cfg.barrier.distanceMargin;

    if strcmpi(mode, 'robust')
        obsSpeedBound = norm(obs(i).velocity) + cfg.robust.velocityUncertainty;
        rhoPrediction = cfg.robust.positionUncertainty + ...
            predStep * cfg.Ts * cfg.robust.velocityUncertainty;
        rhoSample = cfg.robust.sampleMarginScale * cfg.Ts * ...
            (cfg.robot.maxSpeedForMargin + obsSpeedBound);
        rho = rhoPrediction + rhoSample + cfg.robust.modelMargin;
        tau = cfg.barrier.tau;
    elseif strcmpi(mode, 'distance')
        rho = 0.0;
        tau = 0.0;
    else
        rho = 0.0;
        tau = 0.0;
    end

    h(i) = dist - dSafe - tau * closing - rho;
end
end
