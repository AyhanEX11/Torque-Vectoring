function [A, B] = bicycle_matrices(p, vx)
% 2-DOF linear bicycle model. x = [beta; r], u = [delta; Mz]
m = p.m; Iz = p.Iz; lf = p.lf; lr = p.lr; Cf = p.Cf; Cr = p.Cr;
A = [-(Cf + Cr) / (m * vx),      (Cr * lr - Cf * lf) / (m * vx^2) - 1;
     (Cr * lr - Cf * lf) / Iz,   -(Cf * lf^2 + Cr * lr^2) / (Iz * vx)];
B = [Cf / (m * vx),  0;
     Cf * lf / Iz,   1 / Iz];
end
