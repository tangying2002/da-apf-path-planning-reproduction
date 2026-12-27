function R = ga_plan(E, par)
%GA path planning with waypoint chromosomes (projection-repaired)
t0 = tic; rng(par.seed);
np = 26; ng = 45; nw = 8;
ref = baselines.ia_star(E, par);        % informed initialisation
if ref.success && size(ref.P,1) >= nw+2
    ss = [0; cumsum(sqrt(sum(diff(ref.P,1,1).^2,2)))];
    si = linspace(0, ss(end), nw+2).';
    wpi = [interp1(ss, ref.P(:,1), si), interp1(ss, ref.P(:,2), si)];
    wp0 = wpi(2:end-1,:);
else
    baseP = E.S + linspace(0,1,nw+2).'*(E.T-E.S);
    wp0 = project(baseP(2:end-1,:), E, par);
end
pop = repmat(wp0, 1, 1, np) + 25*randn(nw,2,np);
fit = zeros(np,1);
for k = 1:np, fit(k) = fitness(pop(:,:,k), E, par); end
for g = 1:ng
    [~, ord] = sort(fit);
    pop = pop(:,:,ord); fit = fit(ord);
    newpop = pop;
    for k = 3:2:np
        a = pop(:,:,randi(8)); b = pop(:,:,randi(8));
        m = rand(size(a)) < 0.5;
        c1 = a; c1(m) = b(m); c2 = b; c2(m) = a(m);
        c1 = c1 + 8*randn(size(c1)); c2 = c2 + 8*randn(size(c2));
        newpop(:,:,k) = c1; newpop(:,:,k+1) = c2;
    end
    pop = newpop;
    for k = 1:np
        pop(:,:,k) = project(pop(:,:,k), E, par);
        fit(k) = fitness(pop(:,:,k), E, par);
    end
end
[~, best] = min(fit);
P = [E.S; pop(:,:,best); E.T];
P = core.resample_path(P, 3*par.step);
P = core.repair_band(P, E, par, 120);
P = core.shortcut(P, E, par.radius, 80, 9);
if min(core.clearance(E,P)) < par.radius && exist('ref','var') && ref.success
    P = ref.P;
end
R.P = P; R.success = min(core.clearance(E,P)) >= par.radius-1e-6;
R.time = toc(t0); R.iter = ng; R.temper = 0; R.fail='';
m = core.path_metrics(P); R.len=m.len; R.turn=m.turn; R.nturn=m.nturn;
R.clear = min(core.clearance(E,P));
end

function W = project(W, E, par)
h = 1.0;
for it = 1:6
    rho = core.clearance(E, W);
    bad = rho < par.radius + 1;
    if ~any(bad), break; end
    gx = (core.clearance_db(E, W(bad,:)+[h 0]) - core.clearance_db(E, W(bad,:)-[h 0]))/(2*h);
    gy = (core.clearance_db(E, W(bad,:)+[0 h]) - core.clearance_db(E, W(bad,:)-[0 h]))/(2*h);
    gg = [gx gy]; gn = sqrt(sum(gg.^2,2)); gn(gn<1e-9)=1;
    W(bad,:) = W(bad,:) + (par.radius + 1.5 - rho(bad)) .* gg ./ gn;
end
end

function f = fitness(P, E, par)
P = [E.S; P; E.T];
L = sum(sqrt(sum(diff(P,1,1).^2,2)));
c = core.clearance(E, P);
f = L + 300*sum(max(0, par.radius + 2 - c)) + 2e4*sum(c < par.radius);
end
