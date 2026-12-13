function Y = dlc_path(X)
% ISO 3888-1-like double lane change path (tanh form, Falcone et al. 2007), 3.5 m lateral offset
DY = 3.5; X1 = 27.19; X2 = 56.46;
z1 = 2.4 / 25.0  * (X - X1) - 1.2;
z2 = 2.4 / 21.95 * (X - X2) - 1.2;
Y = DY/2 * (1 + tanh(z1)) - DY/2 * (1 + tanh(z2));
end
