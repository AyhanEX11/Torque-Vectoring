% DAY 2 - 7-DOF vehicle model with Pacejka tyres, no torque vectoring (open loop)
clear; clc;
p = params(); vx = 20;

% 1) Small step steer: does the 7-DOF model agree with the linear 2-DOF model?
d0 = deg2rad(1);
opt = struct('delta_fun', @(t) d0*(t >= 0.5));
lg = simulate(p, vx, 3.0, opt);
r_lin = vx / (p.L + p.Kus*vx^2) * d0;
fprintf('delta = 1 deg: r_ss 7-DOF = %.3f deg/s, 2-DOF = %.3f deg/s, difference = %.2f %%\n', ...
    rad2deg(lg.r(end)), rad2deg(r_lin), abs(lg.r(end)-r_lin)/r_lin*100);

figure('Position', [100 100 1400 420]);
subplot(1,3,1); plot(lg.t, rad2deg(lg.r), 'LineWidth', 2); hold on; plot([0 3], rad2deg(r_lin)*[1 1], 'k:');
title('Step 1 deg: 7-DOF vs 2-DOF'); xlabel('t [s]'); ylabel('r [deg/s]'); legend('7-DOF', '2-DOF', 'Location', 'southeast'); grid on;

% 2) Ramp steer (2 deg/s) on dry (mu = 1.0) and wet (mu = 0.4) road
mus = [1.0 0.4];
for k = 1:2
    p.mu = mus(k);
    opt = struct('delta_fun', @(t) deg2rad(2)*max(t - 0.5, 0));
    lg = simulate(p, vx, 4.0, opt);
    fprintf('ramp mu = %.1f: max ay = %.2f g, max beta = %.2f deg\n', mus(k), max(abs(lg.ay))/p.g, rad2deg(max(abs(lg.beta))));
    subplot(1,3,2); plot(rad2deg(lg.delta), lg.ay/p.g, 'LineWidth', 2); hold on;
    subplot(1,3,3); plot(lg.t, rad2deg(lg.beta), 'LineWidth', 2); hold on;
end
subplot(1,3,2); title('Ramp steer: lateral acceleration saturates'); xlabel('\delta [deg]'); ylabel('a_y [g]'); legend('\mu=1.0', '\mu=0.4', 'Location', 'southeast'); grid on;
subplot(1,3,3); title('Ramp steer: sideslip angle'); xlabel('t [s]'); ylabel('\beta [deg]'); legend('\mu=1.0', '\mu=0.4'); grid on;
