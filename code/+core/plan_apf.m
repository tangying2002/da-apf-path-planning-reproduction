function R = plan_apf(E, par)
%PLAN_APF standard artificial potential field (Section 3.1, Eqs. 1-11)
q = E.S; P = q; it = 0; t0 = tic;
heading = atan2(E.T(2)-E.S(2), E.T(1)-E.S(1));
useS = isfield(par,'useSensor') && par.useSensor;
best = norm(q - E.T); noimp = 0;
R.success = false; R.fail = '';
while it < par.maxIter
    it = it + 1;
    if useS
        [F, ~] = core.apf_force_sensor(q, heading, E.T, E, par, 1);
    else
        [F, ~] = core.apf_force(q, E.T, E, par, 1);
    end
    F = F(:).';
    if norm(F) < 1e-9
        R.fail = 'local minimum (F=0)'; break
    end
    q2 = q + par.step * F / norm(F);
    if any(q2(:) < 1) || any(q2(:) > E.n)
        R.fail = 'out of map'; break
    end
    if core.clearance(E, q2) < par.radius
        R.fail = 'trapped / collision'; break
    end
    heading = atan2(q2(2)-q(2), q2(1)-q(1));
    q = q2; P(end+1,:) = q;
    d = norm(q - E.T);
    if d < best - 1e-3, best = d; noimp = 0; else, noimp = noimp + 1; end
    if d <= par.goalTol, R.success = true; break; end
    if noimp > par.patience
        R.fail = 'local minimum (no progress)'; break
    end
end
R.P = P; R.time = toc(t0); R.iter = it;
m = core.path_metrics(P);
R.len = m.len; R.turn = m.turn; R.nturn = m.nturn;
idxI = max(1,3):max(1,size(P,1)-2);
if isempty(idxI), idxI = 1:size(P,1); end
cvec = core.clearance(E, P(idxI,:)); R.clear = min(cvec);
end
