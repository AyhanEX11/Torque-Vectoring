function [T, Mz, cs] = tv_pid(p, cs, x, aux, delta, T_drive, dt)
% Upper-level PI(D): (r_ref - r) -> Mz, filtered derivative, anti-windup; then torque allocator
vx = x(1); r = x(3);
b = dt / (p.tau_ref + dt);
cs.r_ref_f = (1 - b) * cs.r_ref_f + b * yaw_reference(p, vx, delta);
e = cs.r_ref_f - r;
if isnan(cs.e_prev), cs.e_prev = e; end
a = dt / (cs.tau_d + dt);
cs.d_f = (1 - a) * cs.d_f + a * (e - cs.e_prev) / dt;
cs.e_prev = e;

Mz_unsat = cs.Kp * e + cs.Ki * cs.e_int + cs.Kd * cs.d_f;
Mz = min(max(Mz_unsat, -cs.Mz_max), cs.Mz_max);
if Mz == Mz_unsat || sign(e) ~= sign(Mz_unsat)
    cs.e_int = cs.e_int + e * dt;            % anti-windup (clamping)
end
T = allocate_torque(p, T_drive, Mz, aux);
end
