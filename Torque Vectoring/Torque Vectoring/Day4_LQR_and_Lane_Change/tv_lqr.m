function [T, Mz, cs] = tv_lqr(p, cs, x, aux, delta, T_drive, dt)
% LQR + feedforward: Mz = Mz_ff - K(vx) * [beta - beta_ref; r - r_ref; z]
vx = x(1); vy = x(2); r = x(3);
beta = atan2(vy, vx);
b = dt / (p.tau_ref + dt);
cs.r_ref_f = (1 - b) * cs.r_ref_f + b * yaw_reference(p, vx, delta);
r_ref = cs.r_ref_f;
cs.delta_f = (1 - b) * cs.delta_f + b * delta;   % feedforward uses the same filter as r_ref

% 2-DOF steady state: [beta_ref; Mz_ff] that gives r = r_ref
[A, B] = bicycle_matrices(p, vx);
sol = [A(:,1), B(:,2)] \ (-(A(:,2) * r_ref + B(:,1) * cs.delta_f));
beta_ref = sol(1); Mz_ff = sol(2);
if cs.ff_mu_scale, Mz_ff = Mz_ff * min(p.mu, 1); end
Mz_ff = min(max(Mz_ff, -cs.Mz_max), cs.Mz_max);

vxc = min(max(vx, cs.v_grid(1)), cs.v_grid(end));   % hold gains constant outside the grid
K = [interp1(cs.v_grid, cs.K_tab(:,1), vxc), interp1(cs.v_grid, cs.K_tab(:,2), vxc), ...
     interp1(cs.v_grid, cs.K_tab(:,3), vxc)];
e = [beta - beta_ref; r - r_ref; cs.z];
Mz_unsat = Mz_ff - K * e;
Mz = min(max(Mz_unsat, -cs.Mz_max), cs.Mz_max);
if Mz == Mz_unsat || sign(r_ref - r) ~= sign(Mz_unsat)
    cs.z = cs.z + (r - r_ref) * dt;          % anti-windup (clamping)
end
T = allocate_torque(p, T_drive, Mz, aux);
end
