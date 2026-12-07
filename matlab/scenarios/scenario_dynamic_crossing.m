function scenario = scenario_dynamic_crossing(cfg)
%SCENARIO_DYNAMIC_CROSSING Moving obstacles with bounded prediction error.

scenario.name = 'Dynamic crossing';
scenario.z0 = [0.0; 0.0; 0.0; 0.0; 0.0; 0.0];
scenario.goal = [2.45; 2.05; 0.0; 0.0; 0.0; 0.0];
scenario.steps = cfg.simSteps;

scenario.obstacles(1) = make_obstacle([1.10; 1.35], [0.08; -0.14], 0.18, 0.020, 1.0, 0.2);
scenario.obstacles(2) = make_obstacle([1.75; 0.65], [-0.10; 0.16], 0.17, 0.018, 1.4, 1.6);
scenario.obstacles(3) = make_obstacle([2.15; 1.80], [-0.13; -0.04], 0.16, 0.015, 0.8, 2.2);
end

function ob = make_obstacle(p0, v, radius, amp, freq, phase)
ob.p0 = p0;
ob.v = v;
ob.radius = radius;
ob.amp = amp;
ob.freq = freq;
ob.phase = phase;
end

