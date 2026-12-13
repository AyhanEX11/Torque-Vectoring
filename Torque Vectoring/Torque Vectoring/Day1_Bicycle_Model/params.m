function p = params()
% Vehicle parameters - mid-size EV with four independent in-wheel motors.

% --- Body ---
p.m   = 1800.0;      % total mass [kg]
p.Iz  = 2800.0;      % yaw inertia [kg m^2]
p.lf  = 1.30;        % CG -> front axle [m]
p.lr  = 1.50;        % CG -> rear axle [m]
p.L   = p.lf + p.lr; % wheelbase [m]
p.tw  = 1.60;        % track width [m]
p.h   = 0.55;        % CG height [m]
p.g   = 9.81;

% --- Tyres (linear region, PER AXLE) ---
p.Cf  = 150000.0;    % front axle cornering stiffness [N/rad]
p.Cr  = 200000.0;    % rear axle cornering stiffness [N/rad]
p.mu  = 1.0;         % road friction coefficient

% --- Wheel / motor ---
p.Rw    = 0.33;      % wheel radius [m]
p.Iw    = 1.2;       % wheel + rotor inertia [kg m^2]
p.T_max = 800.0;     % max torque per wheel [Nm]
p.tau_m = 0.02;      % motor torque time constant [s]

% --- Pacejka Magic Formula ---
p.Cy = 1.3;   p.Ey = -1.5;     % lateral (By is computed from Cf/Cr)
p.Bx = 15.0;  p.Cx = 1.65;  p.Ex = 0.0;   % longitudinal

% --- Other ---
p.CdA    = 0.28 * 2.3;   % drag coefficient * frontal area [m^2]
p.rho    = 1.2;          % air density [kg/m^3]
p.tau_lt = 0.05;         % load transfer lag [s]

% --- Torque vectoring settings ---
p.Kus_ref = 0.0;     % target understeer gradient (0 = neutral steer)
p.k_mu    = 0.95;    % yaw-rate reference friction margin
p.k_avail = 0.9;     % usable longitudinal capacity per wheel
p.tau_ref = 0.08;    % desired yaw response time constant [s]

% --- Derived ---
p.Kus = p.m / p.L * (p.lr / p.Cf - p.lf / p.Cr);   % understeer gradient [rad/(m/s^2)]
if p.Kus > 0
    p.v_char = sqrt(p.L / p.Kus);                  % characteristic speed [m/s]
else
    p.v_char = Inf;
end
end
