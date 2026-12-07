function dz = tomr_dynamics(~, z, u, p)
%TOMR_DYNAMICS Full-state TOMR dynamics with normalized wheel-voltage input.
%
% State z = [x; y; psi; v_x^b; v_y^b; r], where the last three entries are
% the body-frame translational velocities and yaw rate.

u = min(max(u(:), -1), 1);
nu = z(4:6);
psi = z(3);

R = body_to_world(psi);
qdot = R * nu;

wheelRate = (p.E * nu) / p.r;
motorTorque = (p.n * p.Kt / p.Ra) * (p.Vs * u - p.Kb * p.n * wheelRate);
wheelForce = motorTorque / p.r;
tau = p.E.' * wheelForce;

C = [0,             -p.mEff * nu(3), 0;
     p.mEff * nu(3), 0,              0;
     0,              0,              0];
D = diag([p.bv, p.bv, p.br]);

nudot = p.M \ (tau - C * nu - D * nu);
dz = [qdot; nudot];
end
