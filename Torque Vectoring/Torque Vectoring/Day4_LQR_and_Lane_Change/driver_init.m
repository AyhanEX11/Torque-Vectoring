function ds = driver_init()
% Pure-pursuit driver: preview time, human reaction lag, steering limit
ds.T_preview = 0.6; ds.tau_h = 0.12; ds.delta_max = deg2rad(15); ds.delta = 0;
end
