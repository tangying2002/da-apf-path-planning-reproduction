function [F, rho] = force_vec(P, goal, E, par, T)
%FORCE_VEC vectorised temperature modified APF force at the points P (N x 2)
q = P; 
aT = par.alpha * T; sqT = sqrt(T);
d = q - goal;
sigma = sqrt(sum(d.^2, 2));
% attraction (Eq. 1-4, temperature scaled)
Fa = -par.xi * d / aT;
far = sigma > par.sigma0 * sqT;
if any(far)
    Fa(far, :) = -par.xi * par.sigma0 * d(far, :) ./ sigma(far);
end
% distance field and its gradient
rho = core.clearance(E, q);
h = 1.0;
gx = (core.clearance(E, q + [h 0]) - core.clearance(E, q - [h 0])) / (2*h);
gy = (core.clearance(E, q + [0 h]) - core.clearance(E, q - [0 h])) / (2*h);
phi = par.rho0 * sqT;
act = rho < phi;
coef = zeros(size(rho));
coef(act) = par.kRep * par.eta * (1./rho(act) - 1/phi) ./ rho(act).^2 * T^par.tPow;
F = Fa + [gx gy] .* coef;
end
