function clearance = actual_clearance_values(z, obs, cfg)
%ACTUAL_CLEARANCE_VALUES Physical distance clearance without tightening.

pos = z(1:2);
clearance = zeros(numel(obs), 1);
for i = 1:numel(obs)
    clearance(i) = norm(pos - obs(i).position) - cfg.robot.radius - obs(i).radius;
end
end

