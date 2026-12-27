function R = ia_star(E, par)
%IA_STAR improved A* on a 5 dm grid + line-of-sight smoothing
t0 = tic; g = 5; n = floor(E.n/g); sx = round((1:n)*g - g/2);
Dg = E.D(sx, sx);
free = Dg >= par.radius;
s = nearest(free, n, sx, E.S); t = nearest(free, n, sx, E.T);
gs = inf(n); gs(s) = 0; came = zeros(n); closed = false(n);
H = struct('node', [], 'f', []);
H = push(H, s, 0 + hcost(s, t, n));
found = false;
while ~isempty(H.node)
    [H, u] = pop(H);
    if closed(u), continue; end
    closed(u) = true;
    if u == t, found = true; break; end
    [uy, ux] = ind2sub([n n], u);
    for dy = -1:1
        for dx = -1:1
            if dy==0 && dx==0, continue; end
            vy = uy+dy; vx = ux+dx;
            if vy<1||vy>n||vx<1||vx>n, continue; end
            v = sub2ind([n n], vy, vx);
            if ~free(v) || closed(v), continue; end
            if dy~=0 && dx~=0
                if ~free(sub2ind([n n],uy,vx)) || ~free(sub2ind([n n],vy,ux)), continue; end
            end
            w = g*hypot(dy,dx) * (1 + 5*exp(-Dg(vy,vx)/30));
            ng = gs(u) + w;
            if ng < gs(v)
                gs(v) = ng; came(v) = u;
                H = push(H, v, ng + hcost(v, t, n));
            end
        end
    end
end
R.fail = ''; R.temper = 0;
if ~found
    R.success = false; R.P = [E.S; E.T]; R.fail = 'no path';
else
    seq = t;
    while seq(1) ~= s, seq = [came(seq(1)); seq]; end
    [iy, ix] = ind2sub([n n], seq);
    P = [sx(ix).', sx(iy).'];
    P = [E.S; P; E.T];
    P = core.resample_path(P, par.step);
    P = core.repair_band(P, E, par, 200);
    P = core.shortcut(P, E, par.radius, 120, 7);
    R.P = P;
    R.success = min(core.clearance(E,P)) >= par.radius - 1e-6;
end
R.time = toc(t0); R.iter = numel(seq);
m = core.path_metrics(R.P); R.len = m.len; R.turn = m.turn; R.nturn = m.nturn;
R.clear = min(core.clearance(E, R.P));
end

function k = nearest(free, n, sx, q)
[~, ix] = min(abs(sx-q(1))); [~, iy] = min(abs(sx-q(2)));
ix = max(1,min(n,ix)); iy = max(1,min(n,iy));
if free(iy,ix), k = sub2ind([n n], iy, ix); return; end
best = inf; k = sub2ind([n n], iy, ix);
for R = 1:20
    for dy=-R:R, for dx=-R:R
        if max(abs(dx),abs(dy))~=R, continue; end
        jx=ix+dx; jy=iy+dy;
        if jx<1||jx>n||jy<1||jy>n, continue; end
        if free(jy,jx) && hypot(dx,dy)<best, best=hypot(dx,dy); k=sub2ind([n n],jy,jx); end
    end, end
    if isfinite(best), return; end
end
end

function h = hcost(u, t, n)
[uy, ux] = ind2sub([n n], u); [ty, tx] = ind2sub([n n], t);
dx = abs(ux-tx); dy = abs(uy-ty);
h = 5*(max(dx,dy) + (sqrt(2)-1)*min(dx,dy));
end

function H = push(H, node, f)
H.node(end+1) = node; H.f(end+1) = f;
i = numel(H.f);
while i > 1
    p = floor(i/2);
    if H.f(p) <= H.f(i), break; end
    [H.f(p), H.f(i)] = deal(H.f(i), H.f(p));
    [H.node(p), H.node(i)] = deal(H.node(i), H.node(p));
    i = p;
end
end

function [H, u] = pop(H)
u = H.node(1);
H.node(1) = H.node(end); H.f(1) = H.f(end);
H.node(end) = []; H.f(end) = [];
i = 1; nH = numel(H.f);
while true
    l = 2*i; r = l+1; m = i;
    if l <= nH && H.f(l) < H.f(m), m = l; end
    if r <= nH && H.f(r) < H.f(m), m = r; end
    if m == i, break; end
    [H.f(m), H.f(i)] = deal(H.f(i), H.f(m));
    [H.node(m), H.node(i)] = deal(H.node(i), H.node(m));
    i = m;
end
end
