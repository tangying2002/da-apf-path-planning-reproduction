function [F, U, aux] = apf_force(q, goal, E, par, T)
%APF_FORCE force of the (temperature modified) artificial potential field
%   T = 1  -> standard APF (Eqs. 1-11)
%   T > 1  -> DA-APF (Eqs. 15-17) with a numerically usable temperature law
%             attractive range : sigma0*sqrt(T)
%             repulsive  range : rho0 *sqrt(T)
%             attraction scale : 1/(alpha*T)
q = q(:); goal = goal(:);
if nargin < 5, T = 1; end
aT = par.alpha * T;
sqT = sqrt(T);
sigma = norm(q - goal);
% ---- attractive part -------------------------------------------------
if sigma <= par.sigma0 * sqT
    Ua = 0.5 * par.xi * sigma^2 / aT;
    Fa = -par.xi * (q - goal) / aT;
else
    Ua = par.xi * par.sigma0 * sigma - 0.5 * par.xi * par.sigma0^2;
    Fa = -par.xi * par.sigma0 * (q - goal) / sigma;
end
% ---- repulsive part --------------------------------------------------
[rho, gd] = core.fields(E, q);
phi = par.rho0 * sqT;
if rho <= phi
    Ur = 0.5 * par.eta * (1/rho - 1/phi)^2;
    Fr = par.kRep * par.eta * (1/rho - 1/phi) / rho^2 * gd;
else
    Ur = 0; Fr = [0; 0];
end
nFa = norm(Fa); nFr = norm(Fr);
cap = 6*nFa;
if nFr > cap && nFr > 0
    Fr = Fr * (cap/nFr);
end
F = Fa + Fr;
U = Ua + Ur;
aux.rho = rho; aux.sigma = sigma;
end
