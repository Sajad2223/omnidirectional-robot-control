function R = body_to_world(psi)
%BODY_TO_WORLD Planar rotation from body-frame twist to inertial velocity.

c = cos(psi);
s = sin(psi);
R = [c, -s, 0;
     s,  c, 0;
     0,  0, 1];
end

