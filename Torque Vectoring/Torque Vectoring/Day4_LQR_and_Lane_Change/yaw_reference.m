function r_ref = yaw_reference(p, vx, delta)
% Desired yaw rate: a vehicle with understeer gradient Kus_ref (0 = neutral steer),
% saturated at the friction limit |r| <= k_mu * mu * g / vx
vx = max(vx, 1.0);
r_lin = vx * delta / (p.L + p.Kus_ref * vx^2);
r_max = p.k_mu * p.mu * p.g / vx;
r_ref = min(max(r_lin, -r_max), r_max);
end
