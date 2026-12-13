function [Fx, Fy] = tire_forces(p, alpha, kappa, Fz)
% Pacejka tyres with combined slip: friction ellipse, longitudinal force has priority.
Fzf0 = p.m * p.g * p.lr / (2 * p.L);
Fzr0 = p.m * p.g * p.lf / (2 * p.L);
% Linear cornering stiffness matches the 2-DOF model: By*Cy*(mu*Fz0) = C_alpha per wheel
By = [p.Cf/2 / (p.Cy * p.mu * Fzf0) * [1; 1];
      p.Cr/2 / (p.Cy * p.mu * Fzr0) * [1; 1]];
D = p.mu * Fz;
Fx0 = magic_formula(kappa, p.Bx, p.Cx, D, p.Ex);
Fy0 = magic_formula(alpha, By, p.Cy, D, p.Ey);
ratio = min(max(Fx0 ./ max(D, 1), -1), 1);
Fx = Fx0;
Fy = Fy0 .* sqrt(1 - ratio.^2);
end
