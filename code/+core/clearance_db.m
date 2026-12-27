function d = clearance_db(E, P)
%CLEARANCE_DB bilinear interpolation of the smoothed distance field
n = E.n;
x = min(max(P(:,1), 1), n); y = min(max(P(:,2), 1), n);
x0 = floor(x); y0 = floor(y);
x1 = min(x0 + 1, n); y1 = min(y0 + 1, n);
tx = x - x0; ty = y - y0;
d = (1-tx).*(1-ty).*E.Db(sub2ind([n n],y0,x0)) + tx.*(1-ty).*E.Db(sub2ind([n n],y0,x1)) + ...
    (1-tx).*ty.*E.Db(sub2ind([n n],y1,x0)) + tx.*ty.*E.Db(sub2ind([n n],y1,x1));
end
