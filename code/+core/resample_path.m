function P = resample_path(P, ds)
%RESAMPLE_PATH resample a polyline with (approximately) constant spacing ds
keep = [true; sqrt(sum(diff(P,1,1).^2,2)) > 1e-6];
P = P(keep, :);
s = [0; cumsum(sqrt(sum(diff(P,1,1).^2,2)))];
L = s(end);
if L < 2*ds, return; end
n = max(3, min(1500, round(L/ds) + 1));
si = linspace(0, L, n).';
P = [interp1(s, P(:,1), si, 'linear'), interp1(s, P(:,2), si, 'linear')];
end
