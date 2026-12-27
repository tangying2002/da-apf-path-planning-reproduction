function R = b_rrt(E, par)
%B_RRT bidirectional rapidly exploring random tree
t0 = tic; rng(par.seed);
step = 20; itmax = 2500; bias = 0.15;
Ta = E.S; Tb = E.T; pa = 0; pb = 0;
Pout = []; R.fail=''; R.temper=0;
for it = 1:itmax
    % grow tree A
    if rand < bias, qr = E.T; else, qr = [rand*E.n rand*E.n]; end
    [Ta, pa] = extend(Ta, pa, qr, E, par, step);
    if norm(Ta(end,:)-E.T) < step
        Pout = trace(Ta, pa, size(Ta,1)); break
    end
    % grow tree B
    if rand < bias, qr = E.S; else, qr = [rand*E.n rand*E.n]; end
    [Tb, pb] = extend(Tb, pb, qr, E, par, step);
    % connect
    [Tb, pb] = extend(Tb, pb, Ta(end,:), E, par, step);
    if norm(Tb(end,:)-Ta(end,:)) < 1e-6
        P1 = trace(Ta, pa, size(Ta,1));
        P2 = trace(Tb, pb, size(Tb,1));
        Pout = [P1; flipud(P2(1:end-1,:))];
        break
    end
end
if isempty(Pout)
    R.success=false; R.P=[E.S;E.T]; R.fail='no solution';
else
    P = core.resample_path(Pout, par.step);
    P = core.repair_band(P, E, par, 100);
    P = core.shortcut(P, E, par.radius, 150, 5);
    R.P = P; R.success = min(core.clearance(E,P)) >= par.radius-1e-6;
end
R.time = toc(t0); R.iter = it;
m = core.path_metrics(R.P); R.len=m.len; R.turn=m.turn; R.nturn=m.nturn;
R.clear = min(core.clearance(E,R.P));
end

function [T, par] = extend(T, par, qr, E, par_, step)
% grow the tree one step towards qr
d = sqrt(sum((T - qr).^2, 2));
[~, i] = min(d);
qnew = T(i,:) + step*(qr - T(i,:))/max(d(i),eps);
if core.seg_free(T(i,:), qnew, E, par_.radius)
    T(end+1,:) = qnew; par(end+1) = i;
end
end

function P = trace(T, par, k)
P = T(k,:); j = k;
while par(j) ~= 0
    j = par(j); P = [T(j,:); P];
end
end
