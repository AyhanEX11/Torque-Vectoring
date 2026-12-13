function cs = pid_init(Kp, Ki, Kd)
% PI(D) torque vectoring controller state
cs.type = 'pid';
cs.Kp = Kp; cs.Ki = Ki; cs.Kd = Kd;
cs.Mz_max = 4000; cs.tau_d = 0.02;
cs.e_int = 0; cs.d_f = 0; cs.e_prev = NaN; cs.r_ref_f = 0;
end
