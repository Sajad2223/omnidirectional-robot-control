function p = tomr_params()
%TOMR_PARAMS Physical and electrical parameters for the TOMR model.

p.m = 10.0;
p.J = 0.125;
p.L = 0.17;
p.r = 0.05;
p.Jw = 0.015;
p.Ra = 1.2;
p.Kt = 0.025;
p.Kb = 0.020;
p.n = 27.0;
p.Vs = 24.0;
p.bv = 3.0;
p.br = 0.45;

sqrt3 = sqrt(3);
p.E = [0.0,       1.0,  p.L;
      -sqrt3/2,  -0.5,  p.L;
       sqrt3/2,  -0.5,  p.L];

wheelInertiaBody = (p.Jw / p.r^2) * (p.E.' * p.E);
p.M = diag([p.m, p.m, p.J]) + wheelInertiaBody;
p.mEff = p.M(1,1);
p.JEff = p.M(3,3);
end
