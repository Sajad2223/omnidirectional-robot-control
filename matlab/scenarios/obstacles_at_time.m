function obs = obstacles_at_time(scenario, t, useActual)
%OBSTACLES_AT_TIME Return obstacle positions and velocities.
%
% The nominal prediction is constant velocity. The actual trajectory can
% include a small bounded sinusoidal component to stress the robust margin.

if nargin < 3
    useActual = false;
end

obs = scenario.obstacles;
for i = 1:numel(obs)
    baseP = obs(i).p0 + obs(i).v * t;
    baseV = obs(i).v;
    if useActual && obs(i).amp > 0
        a = obs(i).amp;
        w = obs(i).freq;
        ph = obs(i).phase;
        perturb = a * [sin(w*t + ph); cos(0.7*w*t + ph)];
        perturbV = a * [w*cos(w*t + ph); -0.7*w*sin(0.7*w*t + ph)];
        obs(i).position = baseP + perturb;
        obs(i).velocity = baseV + perturbV;
    else
        obs(i).position = baseP;
        obs(i).velocity = baseV;
    end
end
end

