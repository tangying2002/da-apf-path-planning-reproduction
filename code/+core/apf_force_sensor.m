function [F, U, aux] = apf_force_sensor(q, heading, goal, E, par, T)
%APF_FORCE_SENSOR APF force with the five range sensors of Fig. 5
%   sensors: front, left, right, front-left (45 deg), front-right (-45 deg)
%   each sensor measures the distance along its ray up to rho0
if nargin < 6, T = 1; end
q = q(:); goal = goal(:);
aT = par.alpha * T;
sigma = norm(q - goal);
% attractive part (Eq. 1-4)
if sigma <= par.sigma0 * T
    Ua = 0.5 * par.xi * sigma^2 / aT;
    Fa = -par.xi * (q - goal) / aT;
else
    Ua = par.xi * par.sigma0 * sigma - 0.5 * par.xi * par.sigma0^2;
    Fa = -par.xi * par.sigma0 * (q - goal) / sigma;
end
% repulsive part measured by the five sensors (Eq. 5-9)
angs = [0 45 -45 90 -90] * pi/180;
s = (1:par.rho0).';
Ur = 0; Fr = [0; 0]; rmin = inf;
for k = 1:numel(angs)
    u = [cos(heading + angs(k)); sin(heading + angs(k))];
    pts = q.' + s * u.';
    d = core.clearance(E, pts);
    idx = find(d < 1.0, 1);
    if ~isempty(idx)
        r = max(s(idx), 1);
        rmin = min(rmin, r);
        coef = par.kRep * par.eta * (aT/r - 1/par.rho0) * aT / r^2;
        Fr = Fr - coef * u;
        Ur = Ur + 0.5 * par.kRep * par.eta * (aT/r - 1/par.rho0)^2;
    end
end
F = Fa + Fr;
U = Ua + Ur;
aux.rho = rmin; aux.sigma = sigma;
end
