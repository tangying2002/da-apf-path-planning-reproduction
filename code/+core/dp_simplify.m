function P = dp_simplify(P, eps)
%DP_SIMPLIFY Douglas-Peucker polyline simplification
if size(P,1) < 3, return; end
keep = false(size(P,1),1); keep(1)=true; keep(end)=true;
stack = [1, size(P,1)];
while ~isempty(stack)
    i = stack(end,1); j = stack(end,2); stack(end,:) = [];
    if j <= i+1, continue; end
    a = P(i,:); b = P(j,:);
    ab = b - a; L = norm(ab);
    if L < 1e-9
        d = sqrt(sum((P(i+1:j-1,:)-a).^2,2));
    else
        u = ab/L;
        v = P(i+1:j-1,:) - a;
        proj = v*u.';
        perp = v - proj*u;
        d = sqrt(sum(perp.^2,2));
    end
    [dm, k] = max(d);
    if dm > eps
        kk = i + k;
        keep(kk) = true;
        stack(end+1,:) = [i, kk];
        stack(end+1,:) = [kk, j];
    end
end
P = P(keep,:);
end
