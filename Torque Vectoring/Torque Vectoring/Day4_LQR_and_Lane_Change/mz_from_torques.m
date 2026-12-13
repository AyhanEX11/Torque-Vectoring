function Mz = mz_from_torques(p, T)
% Yaw moment produced by the wheel torques (T: n x 4 or 4 x 1)
T = reshape(T, [], 4);
Mz = (T(:,2) - T(:,1) + T(:,4) - T(:,3)) * p.tw / (2 * p.Rw);
end
