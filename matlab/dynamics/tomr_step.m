function zNext = tomr_step(z, u, Ts, p)
%TOMR_STEP Fourth-order Runge-Kutta step for TOMR dynamics.

k1 = tomr_dynamics(0, z, u, p);
k2 = tomr_dynamics(0, z + 0.5 * Ts * k1, u, p);
k3 = tomr_dynamics(0, z + 0.5 * Ts * k2, u, p);
k4 = tomr_dynamics(0, z + Ts * k3, u, p);
zNext = z + (Ts / 6) * (k1 + 2*k2 + 2*k3 + k4);
zNext(3) = wrap_angle(zNext(3));
end

