function d = clearance(E, P)
%CLEARANCE bilinear interpolation of the distance field at points P (k x 2)
n = E.n;
x = min(max(P(:,1), 1), n);
y = min(max(P(:,2), 1), n);
x0 = floor(x); y0 = floor(y);
x1 = min(x0 + 1, n); y1 = min(y0 + 1, n);
idx00 = sub2ind([n n], y0, x0);
idx10 = sub2ind([n n], y0, x1);
idx01 = sub2ind([n n], y1, x0);
idx11 = sub2ind([n n], y1, x1);
tx = x - x0; ty = y - y0;
d = (1-tx).*(1-ty).*E.D(idx00) + tx.*(1-ty).*E.D(idx10) + ...
    (1-tx).*ty.*E.D(idx01) + tx.*ty.*E.D(idx11);
end
