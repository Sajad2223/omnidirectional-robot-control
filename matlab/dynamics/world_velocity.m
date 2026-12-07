function v = world_velocity(z)
%WORLD_VELOCITY Return inertial translational velocity of the robot center.

R = body_to_world(z(3));
qdot = R * z(4:6);
v = qdot(1:2);
end

