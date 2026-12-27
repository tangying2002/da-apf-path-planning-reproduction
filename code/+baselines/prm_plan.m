function R = prm_plan(E, par)
%PRM probabilistic roadmap + Dijkstra + smoothing
t0 = tic; rng(par.seed);
N = 220; nodes = E.S;
cnt = 0; tries = 0;
while cnt < N && tries < 20*N
    tries = tries + 1;
    q = [rand*E.n, rand*E.n];
    if core.clearance(E, q) >= par.radius + 2
        nodes(end+1,:) = q; cnt = cnt + 1;
    end
end
nodes(end+1,:) = E.T;
M = size(nodes,1); rows=[]; cols=[]; wts=[];
for i = 1:M
    d = sqrt(sum((nodes - nodes(i,:)).^2, 2));
    [~, ord] = sort(d); ord = ord(2:min(7,M));
    for j = ord.'
        if core.seg_free(nodes(i,:), nodes(j,:), E, par.radius)
            rows(end+1,1) = i; cols(end+1,1) = j; wts(end+1,1) = d(j);
        end
    end
end
R.fail=''; R.temper=0;
if isempty(rows)
    R.success=false; R.P=[E.S;E.T]; R.time=toc(t0); R.iter=M; R.len=norm(E.T-E.S); R.turn=0; R.nturn=0; R.clear=0; return
end
G = graph(rows, cols, wts, M);
[seq, ~] = shortestpath(G, 1, M);
if isempty(seq)
    R.success=false; R.P=[E.S;E.T]; R.fail='disconnected';
else
    P = nodes(seq,:);
    P = core.resample_path(P, par.step);
    P = core.repair_band(P, E, par, 150);
    P = core.shortcut(P, E, par.radius, 120, 3);
    R.P = P; R.success = min(core.clearance(E,P)) >= par.radius-1e-6;
end
R.time = toc(t0); R.iter = M;
m = core.path_metrics(R.P); R.len=m.len; R.turn=m.turn; R.nturn=m.nturn;
R.clear = min(core.clearance(E,R.P));
end
