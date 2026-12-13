function F = magic_formula(s, B, C, D, E)
% Pacejka Magic Formula: F = D sin(C atan(B s - E (B s - atan(B s))))
Bs = B .* s;
F = D .* sin(C .* atan(Bs - E .* (Bs - atan(Bs))));
end
