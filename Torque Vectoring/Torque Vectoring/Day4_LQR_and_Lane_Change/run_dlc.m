% DAY 4b - Double lane change (DLC) with a driver model:
% dry road mu = 1.0 at 80 km/h and wet road mu = 0.4 at 60 km/h
clear; clc;
p0 = params();
scen = [1.0 80; 0.4 60];
names = {'TV off', 'PI', 'LQR+FF'};

for s = 1:2
    p = p0; p.mu = scen(s,1); v = scen(s,2) / 3.6;
    css = {[], pid_init(30000, 300000, 0), lqr_init(p, 0.01)};
    fprintf('\n=== mu = %.1f, %d km/h ===\n', scen(s,1), scen(s,2));
    fprintf('%-8s %14s %16s %14s %14s\n', '', 'max path [m]', 'RMS yaw [deg/s]', 'max|beta| [deg]', 'max delta [deg]');
    figure('Position', [100 100 1400 420]);
    Xs = linspace(0, 130, 600);
    subplot(1,2,1); plot(Xs, dlc_path(Xs), 'k--'); hold on;
    for k = 1:3
        opt = struct('driver', true, 'cs', css{k});
        lg = simulate(p, v, 130 / v, opt);
        e = dlc_path(lg.X) - lg.Y;                                   % lateral path error
        rr = arrayfun(@(vv, dd) yaw_reference(p, vv, dd), lg.vx, lg.delta);
        fprintf('%-8s %14.2f %16.2f %14.2f %14.2f\n', names{k}, max(abs(e)), ...
            rad2deg(sqrt(mean((lg.r - rr).^2))), rad2deg(max(abs(lg.beta))), rad2deg(max(abs(lg.delta))));
        subplot(1,2,1); plot(lg.X, lg.Y, 'LineWidth', 2);
        subplot(1,2,2); plot(lg.t, rad2deg(lg.beta), 'LineWidth', 2); hold on;
    end
    subplot(1,2,1); title('Vehicle trajectory'); xlabel('X [m]'); ylabel('Y [m]'); legend(['Reference', names]); grid on;
    subplot(1,2,2); title('Sideslip angle'); xlabel('t [s]'); ylabel('\beta [deg]'); legend(names); grid on;
    sgtitle(sprintf('Double lane change - \\mu = %.1f, %d km/h', scen(s,1), scen(s,2)));
end
