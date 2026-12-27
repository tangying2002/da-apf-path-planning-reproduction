function P = repair_band(P, E, par, nit)
%REPAIR_BAND push a polyline out of obstacles and keep it smooth
h = 1.0;
for it = 1:nit
    rho = core.clearance(E, P);
    bad = rho < par.radius + 0.5;
    if any(bad)
        gx = (core.clearance_db(E, P(bad,:)+[h 0]) - core.clearance_db(E, P(bad,:)-[h 0]))/(2*h);
        gy = (core.clearance_db(E, P(bad,:)+[0 h]) - core.clearance_db(E, P(bad,:)-[0 h]))/(2*h);
        gg = [gx gy]; gn = sqrt(sum(gg.^2,2)); gn(gn<1e-9)=1;
        P(bad,:) = P(bad,:) + (par.radius + 1.0 - rho(bad)) .* gg ./ gn;
    end
    S = zeros(size(P));
    S(2:end-1,:) = P(1:end-2,:) + P(3:end,:) - 2*P(2:end-1,:);
    P = P + 0.10*S;
    P = core.resample_path(P, par.step);
    if ~any(rho < par.radius + 0.5) && it > 20, break; end
end
end
