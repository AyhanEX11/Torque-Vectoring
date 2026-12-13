function [dx, aux] = vehicle_rhs(x, u, p)
% 7-DOF vehicle model.  x (13x1):
%  1 vx, 2 vy, 3 r, 4-7 wheel speeds [FL FR RL RR], 8-11 motor torques, 12 axf, 13 ayf
% u (5x1): [delta; Tcmd_FL; Tcmd_FR; Tcmd_RL; Tcmd_RR]   ISO 8855: delta>0 -> left
vx = x(1); vy = x(2); r = x(3);
w = x(4:7); T = x(8:11); axf = x(12); ayf = x(13);
delta = u(1);
Tcmd = min(max(u(2:5), -p.T_max), p.T_max);

xw = [p.lf; p.lf; -p.lr; -p.lr];
yw = [p.tw/2; -p.tw/2; p.tw/2; -p.tw/2];
dw = [delta; delta; 0; 0];

vxi = vx - r .* yw;
vyi = vy + r .* xw;
vxw =  vxi .* cos(dw) + vyi .* sin(dw);
vyw = -vxi .* sin(dw) + vyi .* cos(dw);

alpha = -atan2(vyw, abs(vxw));
kappa = (w * p.Rw - vxw) ./ max(abs(vxw), 0.5);

Fz = normal_loads(p, axf, ayf);
[Fxw, Fyw] = tire_forces(p, alpha, kappa, Fz);

Fxb = Fxw .* cos(dw) - Fyw .* sin(dw);
Fyb = Fxw .* sin(dw) + Fyw .* cos(dw);

F_drag = 0.5 * p.rho * p.CdA * vx * abs(vx);
sumFx = sum(Fxb) - F_drag;
sumFy = sum(Fyb);
Mz = sum(xw .* Fyb - yw .* Fxb);

ax = sumFx / p.m;
ay = sumFy / p.m;

dx = zeros(13, 1);
dx(1) = ax + r * vy;
dx(2) = ay - r * vx;
dx(3) = Mz / p.Iz;
dx(4:7) = (T - Fxw * p.Rw) / p.Iw;
dx(8:11) = (Tcmd - T) / p.tau_m;
dx(12) = (ax - axf) / p.tau_lt;
dx(13) = (ay - ayf) / p.tau_lt;

if nargout > 1
    aux.alpha = alpha; aux.kappa = kappa; aux.Fz = Fz; aux.Fx = Fxw; aux.Fy = Fyw;
    aux.ax = ax; aux.ay = ay; aux.beta = atan2(vy, vx); aux.Mz_tire = Mz;
end
end
