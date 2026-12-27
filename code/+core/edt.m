function D = edt(B)
%EDT exact squared Euclidean distance transform (Felzenszwalb & Huttenlocher)
%   B : logical matrix, true = obstacle (1-based, row = y, col = x)
INF = 1e10;
[nr, nc] = size(B);
f = INF * ones(nr, nc);
f(B) = 0;
for j = 1:nc
    f(:, j) = dt1d(f(:, j)).';
end
for i = 1:nr
    f(i, :) = dt1d(f(i, :));
end
D = sqrt(f);
end

function d = dt1d(f)
f = f(:).';
n = numel(f);
d = zeros(1, n);
v = zeros(1, n);
z = zeros(1, n + 1);
k = 1;
v(1) = 1;
z(1) = -inf;
z(2) = inf;
for q = 2:n
    s = ((f(q) + q*q) - (f(v(k)) + v(k)*v(k))) / (2*q - 2*v(k));
    while (s <= z(k)) && (k > 1)
        k = k - 1;
        s = ((f(q) + q*q) - (f(v(k)) + v(k)*v(k))) / (2*q - 2*v(k));
    end
    k = k + 1;
    v(k) = q;
    z(k) = s;
    z(k+1) = inf;
end
k = 1;
for q = 1:n
    while z(k+1) < q
        k = k + 1;
    end
    d(q) = (q - v(k))^2 + f(v(k));
end
end
