function lg = simulate(p, vx0, t_end, opt)
% Fixed-step RK4 simulation. Vehicle dt = 0.5 ms, controller/driver at 100 Hz.
% opt.delta_fun : @(t) open-loop steering angle   (or)
% opt.driver    : true -> DLC driver model
% opt.cs        : [] (TV off) | pid_init(...) | lqr_init(...)
% A speed PI keeps vx constant; the run stops if |beta| > 30 deg (spin).
if ~isfield(opt, 'driver'), opt.driver = false; end
if ~isfield(opt, 'cs'), opt.cs = []; end
dt = 5e-4; ctrl_dt = 0.01; Kp_v = 2000; Ki_v = 400; stop_beta = deg2rad(30);
ratio = round(ctrl_dt / dt);
n = round(t_end / dt) + 1;

x = initial_state(p, vx0);
v_ref = vx0;
cs = opt.cs;
if opt.driver, ds = driver_init(); end

lg.t = zeros(n,1); lg.vx = lg.t; lg.vy = lg.t; lg.r = lg.t; lg.beta = lg.t;
lg.ay = lg.t; lg.ax = lg.t; lg.delta = lg.t; lg.X = lg.t; lg.Y = lg.t; lg.psi = lg.t;
lg.Mz_cmd = lg.t; lg.T = zeros(n,4); lg.Fz = lg.T; lg.alpha = lg.T; lg.kappa = lg.T;
lg.spun = false;

X = 0; Y = 0; psi = 0; e_int = 0; u = zeros(5,1); Mz_cmd = 0; delta = 0;
for i = 0:n-1
    t = i * dt;
    if ~opt.driver
        delta = opt.delta_fun(t);
    elseif mod(i, ratio) == 0
        [delta, ds] = driver_step(p, ds, X, Y, psi, x, ctrl_dt);
    end
    [~, aux] = vehicle_rhs(x, [delta; u(2:5)], p);

    if mod(i, ratio) == 0                       % 100 Hz: speed PI + TV
        e_v = v_ref - x(1);
        e_int = e_int + e_v * ctrl_dt;
        F_drag = 0.5 * p.rho * p.CdA * x(1)^2;
        T_drive = F_drag * p.Rw + Kp_v * e_v + Ki_v * e_int;
        if isempty(cs)
            Tcmd = T_drive / 4 * ones(4,1); Mz_cmd = 0;
        elseif strcmp(cs.type, 'pid')
            [Tcmd, Mz_cmd, cs] = tv_pid(p, cs, x, aux, delta, T_drive, ctrl_dt);
        else
            [Tcmd, Mz_cmd, cs] = tv_lqr(p, cs, x, aux, delta, T_drive, ctrl_dt);
        end
        u = [delta; Tcmd];
    end
    u(1) = delta;

    k = i + 1;
    lg.t(k) = t; lg.vx(k) = x(1); lg.vy(k) = x(2); lg.r(k) = x(3);
    lg.beta(k) = aux.beta; lg.ay(k) = aux.ay; lg.ax(k) = aux.ax; lg.delta(k) = delta;
    lg.X(k) = X; lg.Y(k) = Y; lg.psi(k) = psi; lg.Mz_cmd(k) = Mz_cmd;
    lg.T(k,:) = x(8:11)'; lg.Fz(k,:) = aux.Fz'; lg.alpha(k,:) = aux.alpha'; lg.kappa(k,:) = aux.kappa';

    if abs(aux.beta) > stop_beta                % spin -> stop
        f = fieldnames(lg);
        for j = 1:numel(f)
            if ~islogical(lg.(f{j})), lg.(f{j}) = lg.(f{j})(1:k, :); end
        end
        lg.spun = true; return;
    end

    x = rk4_step(x, u, p, dt);
    psi = psi + x(3) * dt;
    X = X + (x(1) * cos(psi) - x(2) * sin(psi)) * dt;
    Y = Y + (x(1) * sin(psi) + x(2) * cos(psi)) * dt;
end
end

function xn = rk4_step(x, u, p, dt)
k1 = vehicle_rhs(x, u, p);
k2 = vehicle_rhs(x + dt/2 * k1, u, p);
k3 = vehicle_rhs(x + dt/2 * k2, u, p);
k4 = vehicle_rhs(x + dt * k3, u, p);
xn = x + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
end
