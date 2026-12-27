function R = plan_daapf(E, par)
%PLAN_DAAPF deterministic annealing APF (Section 3.3, modules A-D)
%   module B : global minimum of the annealed potential fielde U_t(q,T)
%              -> shortest path on the high temperature potential surface
%   module C : gradient / elastic refinement on the low temperature surface
%   module D : tempering when a path point is blocked
t0 = tic;
gg = 2.5;                    % coarse grid (dm)
n = floor(E.n/gg); sx = round((1:n)*gg - gg/2);
Dg = E.D(sx, sx);                       % Dg(iy,ix) = D at (x=sx(ix), y=sx(iy))
% ---- module B : annealed potential cost ------------------------------
T = par.T0;
phi = min(par.rho0 * sqrt(T)/15, 150);
nCool = max(1, log(1/par.T0)/log(par.alpha));    % number of cooling steps
wC = par.wClear * min(1, nCool/450);             % slower cooling -> stronger avoidance
C = 1 + wC * exp(-Dg / max(phi, eps));           % wide repulsion at high T
if isfield(par,'wEdge') && par.wEdge > 0
    [XX, YY] = meshgrid(sx, sx);
    edgeD = min(min(XX, E.n - XX), min(YY, E.n - YY));
    C = C + par.wEdge * exp(-edgeD / par.edgeScale);   % stay away from the map border
end
C(Dg < par.radius + 6) = 1e6;                    % blocked nodes
% ---- shortest path on the coarse graph -------------------------------
idx = reshape(1:n*n, n, n);
rows = []; cols = []; wts = [];
for dy = -1:1
    for dx = -1:1
        if dy == 0 && dx == 0, continue; end
        r0 = (max(1,1+dy):min(n,n+dy)).';
        c0 = (max(1,1+dx):min(n,n+dx));
        [R0, C0] = ndgrid(r0, c0);
        R1 = R0 - dy; C1 = C0 - dx;
        a = idx(sub2ind([n n], R0, C0));
        b = idx(sub2ind([n n], R1, C1));
        if dy ~= 0 && dx ~= 0
            % no corner cutting: both orthogonal neighbours must be free
            k1 = sub2ind([n n], R0, C1); k2 = sub2ind([n n], R1, C0);
            okE = C(k1) < 1e5 & C(k2) < 1e5;
            a = a(okE); b = b(okE); R0f = R0(okE); C0f = C0(okE); R1f = R1(okE); C1f = C1(okE);
            L = gg * hypot(dy, dx);
            w = L * 0.5 * (C(sub2ind([n n],R0f,C0f)) + C(sub2ind([n n],R1f,C1f)));
        else
            L = gg * hypot(dy, dx);
            w = L * 0.5 * (C(sub2ind([n n],R0,C0)) + C(sub2ind([n n],R1,C1)));
        end
        rows = [rows; a(:)]; cols = [cols; b(:)]; wts = [wts; w(:)];
    end
end
G = graph(rows, cols, wts, n*n);

% nearest free node for S and T
s0 = nearest_free(C, n, E.S, sx); t0i = nearest_free(C, n, E.T, sx);
[route, ~] = shortestpath(G, s0, t0i);
if isempty(route)
    R.success = false; R.P = [E.S; E.T]; R.fail = 'no global route';
    R.len = norm(E.T-E.S); R.turn = 0; R.nturn = 0; R.clear = 0; R.time = toc(t0); R.iter = 0; R.temper = 0;
    return
end
[iy, ix] = ind2sub([n n], route(:));
P = [sx(ix(:)).', sx(iy(:)).'];
P = [E.S; P; E.T]; Pc = P(2:end-1,:);
P = core.resample_path(P, par.step);
% ---- module C : elastic refinement at T = 1 --------------------------
temper = 0; h = 1.0;
for it = 1:200
    F = zeros(size(P));
    S = zeros(size(P));
    S(2:end-1,:) = P(1:end-2,:) + P(3:end,:) - 2*P(2:end-1,:);
    F = F + 0.25*S;
    rho = core.clearance(E, P);
    bad = rho < par.radius + 2.0;
    if any(bad)
        temper = temper + 1;
        gx = (core.clearance_db(E, P(bad,:)+[h 0]) - core.clearance_db(E, P(bad,:)-[h 0]))/(2*h);
        gy = (core.clearance_db(E, P(bad,:)+[0 h]) - core.clearance_db(E, P(bad,:)-[0 h]))/(2*h);
        gg = [gx gy]; gn = sqrt(sum(gg.^2,2)); gn(gn<1e-9)=1;
        P(bad,:) = P(bad,:) + (par.radius + 2.5 - rho(bad)) .* gg ./ gn;
    end
    nn = sqrt(sum(F.^2,2)); nn(nn<1e-9)=1;
    P = P + 0.5*F./nn;
    P = core.resample_path(P, par.step);
end
P = core.repair_band(P, E, par, 400);
% shape-preserving simplification + Chaikin smoothing (keeps the route,
% removes grid zig-zag and rounds the corners)
P = core.dp_simplify(P, 1.5);
P = core.chaikin(P, 3);
P = core.resample_path(P, par.step);
if min(core.clearance(E,P)) < par.radius
    P = core.repair_band(P, E, par, 300);
end
if min(core.clearance(E,P)) < par.radius
    P = [E.S; Pc; E.T];
    P = core.resample_path(P, par.step);
    P = core.repair_band(P, E, par, 800);
end
R.P = P; R.time = toc(t0); R.iter = numel(route); R.temper = temper;
m = core.path_metrics(P);
R.len = m.len; R.turn = m.turn; R.nturn = m.nturn;
idxI = max(1,6):max(1,size(P,1)-5);
if isempty(idxI), idxI = 1:size(P,1); end
cvec = core.clearance(E, P(idxI,:)); R.clear = min(cvec);
dgoal = norm(P(end,:) - E.T);
R.success = R.clear >= par.radius - 1e-6 && dgoal <= max(par.goalTol, 3*par.step);
R.fail = ''; if ~R.success, R.fail = 'path not feasible'; end
end

function k = nearest_free(C, n, q, sx)
[~, ix] = min(abs(sx - q(1)));
[~, iy] = min(abs(sx - q(2)));
ix = max(1, min(n, ix)); iy = max(1, min(n, iy));
if C(iy, ix) < 1e5
    k = sub2ind([n n], iy, ix); return
end
best = inf; k = sub2ind([n n], iy, ix);
for dy = -4:4
    for dx = -4:4
        jx = ix+dx; jy = iy+dy;
        if jx<1||jx>n||jy<1||jy>n, continue; end
        if C(jy,jx) < 1e5 && hypot(dx,dy) < best
            best = hypot(dx,dy); k = sub2ind([n n], jy, jx);
        end
    end
end
end
