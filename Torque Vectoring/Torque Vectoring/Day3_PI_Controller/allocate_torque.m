function T = allocate_torque(p, T_drive, Mz, aux)
% Rule-based torque allocation: T_drive is split equally, Mz is split between
% front/rear in proportion to axle load, and each wheel is limited by its
% remaining friction capacity (friction ellipse).
Fz = aux.Fz; Fy = aux.Fy;
Fz_f = Fz(1) + Fz(2); Fz_r = Fz(3) + Fz(4);
share_f = Fz_f / (Fz_f + Fz_r);
dT_f = share_f * Mz * p.Rw / p.tw;
dT_r = (1 - share_f) * Mz * p.Rw / p.tw;
T = T_drive / 4 + [-dT_f; dT_f; -dT_r; dT_r];     % FL FR RL RR

Fx_avail = sqrt(max((p.mu * Fz).^2 - Fy.^2, 0));
T_lim = min(p.T_max, p.k_avail * Fx_avail * p.Rw);
T = min(max(T, -T_lim), T_lim);
end
