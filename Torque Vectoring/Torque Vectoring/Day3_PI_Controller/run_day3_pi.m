% DAY 3 - PI torque vectoring controller (closed loop)
clear; clc;
p = params(); vx = 20; d0 = deg2rad(2);
r_ref = yaw_reference(p, vx, d0);
names = {'TV off', 'PI'};

% 1) Step steer 2 deg at 72 km/h, dry road
figure('Position', [100 100 1400 420]);
for k = 1:2
    opt = struct('delta_fun', @(t) d0*(t >= 0.5));
    if k == 2, opt.cs = pid_init(30000, 300000, 0); else, opt.cs = []; end
    lg = simulate(p, vx, 3.0, opt);
    fprintf('%-7s r_ss error = %+6.2f %%   Mz_ss = %5.0f Nm   wheel torques [FL FR RL RR] = [%s] Nm\n', ...
        names{k}, (lg.r(end)-r_ref)/r_ref*100, lg.Mz_cmd(end), num2str(round(lg.T(end,:))));
    subplot(1,3,1); plot(lg.t, rad2deg(lg.r), 'LineWidth', 2); hold on;
    if k == 2, subplot(1,3,2); plot(lg.t, lg.T, 'LineWidth', 1.5); end
end
subplot(1,3,1); plot([0 3], rad2deg(r_ref)*[1 1], 'k:'); title('Step steer 2 deg, 72 km/h'); xlabel('t [s]'); ylabel('r [deg/s]'); legend([names, {'Target'}], 'Location', 'southeast'); grid on;
subplot(1,3,2); title('PI: wheel torques'); xlabel('t [s]'); ylabel('T [Nm]'); legend('FL', 'FR', 'RL', 'RR'); grid on;

% 2) Ramp steer on a wet road: the saturated reference keeps the car stable
p.mu = 0.4;
for k = 1:2
    opt = struct('delta_fun', @(t) deg2rad(2)*max(t - 0.5, 0));
    if k == 2, opt.cs = pid_init(30000, 300000, 0); else, opt.cs = []; end
    lg = simulate(p, vx, 3.0, opt);
    fprintf('mu = 0.4 ramp, %-7s max ay = %.3f g   max |beta| = %.2f deg\n', names{k}, max(abs(lg.ay))/p.g, rad2deg(max(abs(lg.beta))));
    subplot(1,3,3); plot(lg.t, rad2deg(lg.beta), 'LineWidth', 2); hold on;
end
subplot(1,3,3); title('\mu=0.4 ramp: sideslip angle'); xlabel('t [s]'); ylabel('\beta [deg]'); legend(names); grid on;
