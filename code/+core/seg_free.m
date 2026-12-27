function ok = seg_free(a, b, E, radius)
%SEG_FREE true if the straight segment a-b keeps clearance >= radius
L = norm(b - a);
if L < 1e-9, ok = true; return; end
n = max(2, ceil(L / 2.0));
t = linspace(0, 1, n).';
P = a + t * (b - a);
ok = all(core.clearance(E, P) >= radius);
end
