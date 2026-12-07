function scenario = scenario_randomized_crossing(cfg, trialIndex)
%SCENARIO_RANDOMIZED_CROSSING Randomized moving-obstacle stress scenario.

if nargin < 2
    trialIndex = 1;
end

if isfield(cfg, 'validation') && isfield(cfg.validation, 'seed')
    seed = cfg.validation.seed + 104729 * trialIndex;
else
    seed = trialIndex;
end
stream = RandStream('mt19937ar', 'Seed', seed);

scenario.name = sprintf('Randomized crossing %02d', trialIndex);
scenario.z0 = [0.0; 0.0; 0.0; 0.0; 0.0; 0.0];
scenario.goal = [2.45; 2.05; 0.0; 0.0; 0.0; 0.0];
scenario.steps = cfg.simSteps;

for i = 1:3
    accepted = false;
    for attempt = 1:40
        p0 = [0.75 + 1.65 * rand(stream); 0.40 + 1.45 * rand(stream)];
        v = [0.24 * (rand(stream) - 0.5); 0.26 * (rand(stream) - 0.5)];
        radius = 0.14 + 0.06 * rand(stream);
        if norm(p0 - scenario.z0(1:2)) > 0.55 && norm(p0 - scenario.goal(1:2)) > 0.55
            accepted = true;
            break;
        end
    end
    if ~accepted
        p0 = [0.85 + 0.35*i; 0.45 + 0.25*i];
        v = [0.07*(-1)^i; 0.09*(-1)^(i+1)];
        radius = 0.16;
    end
    amp = 0.012 + 0.026 * rand(stream);
    freq = 0.7 + 1.1 * rand(stream);
    phase = 2*pi*rand(stream);
    scenario.obstacles(i) = make_obstacle(p0, v, radius, amp, freq, phase);
end
end

function ob = make_obstacle(p0, v, radius, amp, freq, phase)
ob.p0 = p0;
ob.v = v;
ob.radius = radius;
ob.amp = amp;
ob.freq = freq;
ob.phase = phase;
end
