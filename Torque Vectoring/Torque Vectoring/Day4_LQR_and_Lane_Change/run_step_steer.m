% DAY 4a - Step steer delta = 2 deg, 72 km/h, mu = 1: TV off / PI / LQR+FF
clear; clc;
p = params();
vx = 20; d0 = deg2rad(2);
opt.delta_fun = @(t) d0 * (t >= 0.5);
names = {'TV off', 'PI', 'LQR+FF'};
css = {[], pid_init(30000, 300000, 0), lqr_init(p, 0.01)};
r_ref = yaw_reference(p, vx, d0);

figure('Position', [100 100 1400 420]);
for k = 1:3
    opt.cs = css{k};
    lg = simulate(p, vx, 3.0, opt);
    fprintf('%-7s r_ss error = %+6.2f %%   beta_ss = %5.2f deg   Mz_ss = %5.0f Nm\n', ...
        names{k}, (lg.r(end) - r_ref) / r_ref * 100, rad2deg(lg.beta(end)), lg.Mz_cmd(end));
    subplot(1,3,1); plot(lg.t, rad2deg(lg.r), 'LineWidth', 2); hold on;
    subplot(1,3,2); plot(lg.t, rad2deg(lg.beta), 'LineWidth', 2); hold on;
    subplot(1,3,3); plot(lg.t, lg.Mz_cmd / 1e3, 'LineWidth', 2); hold on;
end
subplot(1,3,1); plot([0 3], rad2deg(r_ref)*[1 1], 'k:'); title('Yaw rate'); xlabel('t [s]'); ylabel('r [deg/s]'); legend([names, {'Target'}], 'Location', 'southeast'); grid on;
subplot(1,3,2); title('Sideslip angle'); xlabel('t [s]'); ylabel('\beta [deg]'); legend(names); grid on;
subplot(1,3,3); title('Yaw moment command'); xlabel('t [s]'); ylabel('M_z [kNm]'); legend(names); grid on;
sgtitle('Step steer \delta = 2 deg, 72 km/h, \mu = 1.0');
