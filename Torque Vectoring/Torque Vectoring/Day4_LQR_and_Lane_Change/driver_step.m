function [delta, ds] = driver_step(p, ds, X, Y, psi, x, dt)
% One driver update: look ahead along the heading, steer toward the DLC path
vx = max(x(1), 1.0);
Lp = vx * ds.T_preview;
Xp = X + Lp * cos(psi);
Yp = Y + Lp * sin(psi);
e_lat = dlc_path(Xp) - Yp;
d_cmd = atan(2 * p.L * e_lat / Lp^2);
d_cmd = min(max(d_cmd, -ds.delta_max), ds.delta_max);
a = dt / (ds.tau_h + dt);
ds.delta = (1 - a) * ds.delta + a * d_cmd;
delta = ds.delta;
end
