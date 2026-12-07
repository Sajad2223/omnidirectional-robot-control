function u = backup_controller(z, uPrev, cfg, p)
%BACKUP_CONTROLLER Rate-limited braking input used when NMPC is infeasible.

stopGoal = [z(1); z(2); z(3); 0; 0; 0];
uNom = nominal_tomr_input(z, stopGoal, cfg, p);
u = min(max(uNom, uPrev + cfg.input.duMin), uPrev + cfg.input.duMax);
u = min(max(u, cfg.input.uMin), cfg.input.uMax);
end

