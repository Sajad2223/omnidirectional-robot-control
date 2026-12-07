function u = nominal_tomr_input(z, goal, cfg, p)
%NOMINAL_TOMR_INPUT Smooth go-to-goal voltage command used for warm starts.

pos = z(1:2);
psi = z(3);
nu = z(4:6);
R = body_to_world(psi);
vWorld = R(1:2,:) * nu;

ePos = goal(1:2) - pos;
vDesWorld = 0.85 * ePos;
vNorm = norm(vDesWorld);
if vNorm > 0.75
    vDesWorld = 0.75 * vDesWorld / vNorm;
end

vDesBody = R(1:2,1:2).' * vDesWorld;
psiError = wrap_angle(goal(3) - psi);
nuDes = [vDesBody; 0.8 * psiError];

accDes = 4.0 * (nuDes - nu);
accDes = max(min(accDes, [2.0; 2.0; 2.5]), [-2.0; -2.0; -2.5]);

tau = p.M * accDes + diag([p.bv, p.bv, p.br]) * nu;
wheelForce = pinv(p.E.') * tau;
wheelTorque = wheelForce * p.r;
wheelRate = (p.E * nu) / p.r;
voltage = (p.Ra / (p.n * p.Kt)) * wheelTorque + p.Kb * p.n * wheelRate;
u = voltage / p.Vs;
u = min(max(u, cfg.input.uMin), cfg.input.uMax);
end

