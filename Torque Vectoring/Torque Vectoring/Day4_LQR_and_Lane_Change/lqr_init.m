function cs = lqr_init(p, dt)
% Gain-scheduled discrete LQR. State: [e_beta; e_r; integral(e_r)]
% No toolbox needed: discretisation with expm, DARE solved by Riccati iteration.
% Bryson weights: 1 deg sideslip, 2 deg/s yaw rate, 0.5 deg integral, 3 kNm moment.
cs.type = 'lqr';
e_beta_max = deg2rad(1.0); e_r_max = deg2rad(2.0); z_max = deg2rad(0.5);
Mz_rho = 3000; cs.Mz_max = 4000; cs.ff_mu_scale = true;

Q = diag([1/e_beta_max^2, 1/e_r_max^2, 1/z_max^2]);
R = 1 / Mz_rho^2;
cs.v_grid = (5:2.5:45)';
cs.K_tab = zeros(numel(cs.v_grid), 3);
for i = 1:numel(cs.v_grid)
    [A, B] = bicycle_matrices(p, cs.v_grid(i));
    Aa = [A, zeros(2,1); 0 1 0];
    Ba = [B(:,2); 0];
    M = expm([Aa, Ba; zeros(1,4)] * dt);       % zero-order-hold discretisation
    Ad = M(1:3, 1:3); Bd = M(1:3, 4);
    P = Q;
    for it = 1:20000                            % DARE: Riccati iteration
        Kt = (R + Bd' * P * Bd) \ (Bd' * P * Ad);
        Pn = Ad' * P * Ad - Ad' * P * Bd * Kt + Q;
        if max(abs(Pn(:) - P(:))) < 1e-9 * max(abs(P(:))), P = Pn; break; end
        P = Pn;
    end
    cs.K_tab(i, :) = (R + Bd' * P * Bd) \ (Bd' * P * Ad);
end
cs.z = 0; cs.r_ref_f = 0; cs.delta_f = 0;
end
