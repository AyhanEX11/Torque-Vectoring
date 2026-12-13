function Fz = normal_loads(p, axf, ayf)
% Static load + quasi-static load transfer. Order: [FL; FR; RL; RR]
Fzf0 = p.m * p.g * p.lr / (2 * p.L);
Fzr0 = p.m * p.g * p.lf / (2 * p.L);
dFz_long  = p.m * axf * p.h / p.L;
dFz_lat_f = p.m * ayf * p.h / p.tw * p.lr / p.L;
dFz_lat_r = p.m * ayf * p.h / p.tw * p.lf / p.L;
Fz = [Fzf0 - dFz_long/2 - dFz_lat_f;
      Fzf0 - dFz_long/2 + dFz_lat_f;
      Fzr0 + dFz_long/2 - dFz_lat_r;
      Fzr0 + dFz_long/2 + dFz_lat_r];
Fz = max(Fz, 0);
end
