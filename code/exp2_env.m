function E = exp2_env(seed)
%EXP2_ENV 500 x 500 dm map with 50 square obstacles (side 20 or 40 dm)
rng(seed);
n = 500; G = false(n); cnt = 0; guard = 0;
while cnt < 50 && guard < 20000
    guard = guard + 1;
    s = 20 + 20*(rand < 0.5);
    x = randi(n - s - 10); y = randi(n - s - 10);
    if ~any(any(G(y:y+s, x:x+s)))
        G(y:y+s, x:x+s) = true; cnt = cnt + 1;
    end
end
E.n = n; E.G = G; E.D = core.edt(G);
E.Db = conv2(E.D, ones(5)/25, 'same');
E.S = [20 20]; E.T = [480 480]; E.name = 'RND';
E.S = snap(E, E.S); E.T = snap(E, E.T);
end

function q = snap(E, q)
if core.clearance(E, q) >= 8, q = q; return; end
best = inf; qq = q;
for R = 1:80
    for dx = -R:R
        for dy = -R:R
            if max(abs(dx),abs(dy)) ~= R, continue; end
            p = [min(max(q(1)+dx,2),E.n-1), min(max(q(2)+dy,2),E.n-1)];
            if core.clearance(E,p) >= 8 && hypot(dx,dy) < best
                best = hypot(dx,dy); qq = p;
            end
        end
    end
    if isfinite(best), q = qq; return; end
end
end
