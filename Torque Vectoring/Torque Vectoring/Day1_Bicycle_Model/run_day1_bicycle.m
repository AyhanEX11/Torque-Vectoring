% DAY 1 - 2-DOF bicycle model: understeer and how much yaw moment TV needs
clear; clc;
p = params();
fprintf('Understeer gradient K_us = %.3f mrad/(m/s^2) = %.2f deg/g\n', p.Kus*1e3, rad2deg(p.Kus)*p.g);
fprintf('Characteristic speed     = %.1f m/s (%.0f km/h)\n', p.v_char, p.v_char*3.6);

% 1) Step steer: delta = 2 deg at 72 km/h, no yaw moment (Mz = 0)
vx = 20; d0 = deg2rad(2);
[A, B] = bicycle_matrices(p, vx);
f = @(t, x) A*x + B*[d0*(t >= 0.5); 0];
[t, X] = ode45(f, [0 4], [0; 0], odeset('MaxStep', 1e-3));
r_ana = vx / (p.L + p.Kus*vx^2) * d0;        % analytical steady-state yaw rate
r_neu = vx / p.L * d0;                       % neutral-steer target
fprintf('\nr_ss simulated = %.4f deg/s | analytical = %.4f deg/s | error = %.4f %%\n', ...
    rad2deg(X(end,2)), rad2deg(r_ana), abs(X(end,2)-r_ana)/r_ana*100);
fprintf('Neutral-steer target = %.4f deg/s -> vehicle turns %.1f %% less (understeer)\n', ...
    rad2deg(r_neu), 100*(1 - r_ana/r_neu));

% 2) Steady-state Mz needed for neutral steer: solve A*[beta; r_neu] + B*[d0; Mz] = 0
sol = [A(:,1), B(:,2)] \ (-(A(:,2)*r_neu + B(:,1)*d0));
fprintf('Mz needed for neutral steer = %.0f Nm -> +/-%.0f Nm per wheel\n', sol(2), sol(2)*p.Rw/p.tw/2);

% 3) Yaw gain and eigenvalues versus speed
v = linspace(5, 45, 81); g_car = v ./ (p.L + p.Kus*v.^2); g_neu = v / p.L;
ev = zeros(2, numel(v));
for k = 1:numel(v), [Ak, ~] = bicycle_matrices(p, v(k)); ev(:,k) = eig(Ak); end

figure('Position', [100 100 1400 420]);
subplot(1,3,1); plot(t, rad2deg(X(:,2)), 'LineWidth', 2); hold on;
plot([0 4], rad2deg(r_ana)*[1 1], 'k:', [0 4], rad2deg(r_neu)*[1 1], 'r--');
title('Step steer: yaw rate'); xlabel('t [s]'); ylabel('r [deg/s]'); legend('Model', 'Analytical', 'Neutral target', 'Location', 'southeast'); grid on;
subplot(1,3,2); plot(v*3.6, g_car, 'LineWidth', 2); hold on; plot(v*3.6, g_neu, 'r--', 'LineWidth', 2);
title('Yaw-rate gain r/\delta'); xlabel('Speed [km/h]'); ylabel('[1/s]'); legend('Vehicle (understeer)', 'Neutral target', 'Location', 'northwest'); grid on;
subplot(1,3,3); plot(v*3.6, real(ev), 'LineWidth', 2);
title('Eigenvalues (real part)'); xlabel('Speed [km/h]'); ylabel('Re(\lambda) [1/s]'); grid on;
