function [rho, gd] = fields(E, q)
%FIELDS distance to obstacle and its gradient at a continuous point
n = E.n;
x = min(max(q(1), 1), n);
y = min(max(q(2), 1), n);
% bilinear interpolation of the distance field
x0 = floor(x); y0 = floor(y);
x1 = min(x0 + 1, n); y1 = min(y0 + 1, n);
tx = x - x0; ty = y - y0;
rho = (1-tx)*(1-ty)*E.D(y0,x0) + tx*(1-ty)*E.D(y0,x1) + ...
      (1-tx)*ty*E.D(y1,x0) + tx*ty*E.D(y1,x1);
% central differences of D (clamped)
h = 1.0;
xs = min(max(x-h,1),n); xe = min(max(x+h,1),n);
ys = min(max(y-h,1),n); ye = min(max(y+h,1),n);
gx = (interp2(E.D, xe, y, 'linear', E.D(y0,x0)) - interp2(E.D, xs, y, 'linear', E.D(y0,x0))) / max(xe-xs, eps);
gy = (interp2(E.D, x, ye, 'linear', E.D(y0,x0)) - interp2(E.D, x, ys, 'linear', E.D(y0,x0))) / max(ye-ys, eps);
gd = [gx; gy];
nn = norm(gd);
if nn > 1e-9
    gd = gd / nn;
else
    gd = [0; 0];
end
end
