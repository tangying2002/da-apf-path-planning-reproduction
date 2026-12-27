function R = plan_daapf_dyn(E, par)
%PLAN_DAAPF_DYN online DA-APF (Eqs. 15-17) with annealing and tempering
q = E.S; P = q; it = 0; t0 = tic; T = par.T0;
Tlog = T; temper = 0; noimp = 0; best = norm(q - E.T);
tempering = false; hold = 0;
R.success = false; R.fail = '';
while it < par.maxIter
    it = it + 1;
    if tempering
        T = min(T / par.alpha, par.T0); hold = hold - 1;
        if hold <= 0, tempering = false; end
    else
        T = max(par.alpha * T, 1);
    end
    [F, ~] = core.apf_force(q, E.T, E, par, T); F = F(:).';
    if norm(F) < 1e-9
        temper = temper + 1;
        if temper > 200, R.fail = 'no force'; break; end
        tempering = true; hold = par.temperHold; continue
    end
    q2 = q + par.step * F / norm(F);
    q2 = min(max(q2, 2), E.n-1);
    if core.clearance(E, q2) < par.radius
        temper = temper + 1;
        if temper > 200, R.fail = 'cannot escape'; break; end
        tempering = true; hold = par.temperHold; Tlog(end+1) = T; continue
    end
    q = q2; P(end+1,:) = q; Tlog(end+1) = T;
    d = norm(q - E.T);
    if d < best - 1e-3, best = d; noimp = 0; else, noimp = noimp + 1; end
    if d <= par.goalTol, R.success = true; break; end
    if noimp > par.patience
        temper = temper + 1;
        if temper > 200, R.fail = 'no progress'; break; end
        tempering = true; hold = par.temperHold; noimp = 0;
    end
end
R.P = P; R.time = toc(t0); R.iter = it; R.T = Tlog; R.temper = temper;
m = core.path_metrics(P); R.len = m.len; R.turn = m.turn; R.nturn = m.nturn;
idxI = 3:max(3,size(P,1)-2); c = core.clearance(E,P(idxI,:)); R.clear = min(c);
end
