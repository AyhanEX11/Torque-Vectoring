function x = initial_state(p, vx0)
% Straight-line cruise at vx0: wheels rolling, motors cancelling aero drag
x = zeros(13, 1);
x(1) = vx0;
x(4:7) = vx0 / p.Rw;
F_drag = 0.5 * p.rho * p.CdA * vx0^2;
x(8:11) = F_drag * p.Rw / 4;
end
