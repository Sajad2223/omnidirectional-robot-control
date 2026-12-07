function scenario = scenario_static_clutter(cfg)
%SCENARIO_STATIC_CLUTTER Static circular obstacles in a confined workspace.

scenario.name = 'Static clutter';
scenario.z0 = [0.0; 0.1; 0.0; 0.0; 0.0; 0.0];
scenario.goal = [2.35; 1.80; 0.0; 0.0; 0.0; 0.0];
scenario.steps = cfg.simSteps;

scenario.obstacles(1) = make_obstacle([0.72; 0.72], [0.0; 0.0], 0.19);
scenario.obstacles(2) = make_obstacle([1.34; 1.08], [0.0; 0.0], 0.20);
scenario.obstacles(3) = make_obstacle([1.72; 1.55], [0.0; 0.0], 0.17);
end

function ob = make_obstacle(p0, v, radius)
ob.p0 = p0;
ob.v = v;
ob.radius = radius;
ob.amp = 0.0;
ob.freq = 1.0;
ob.phase = 0.0;
end

