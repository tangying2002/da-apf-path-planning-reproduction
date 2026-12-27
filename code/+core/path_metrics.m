function m = path_metrics(P)
%PATH_METRICS length, smoothness and mean clearance of a polyline
if size(P,1) < 2
    m.len = 0; m.turn = 0; m.nturn = 0; return
end
d = diff(P, 1, 1);
m.len = sum(sqrt(sum(d.^2, 2)));
seg = sqrt(sum(d.^2, 2));
seg(seg < 1e-9) = [];
if numel(seg) >= 2
    u = d ./ sqrt(sum(d.^2, 2));
    u(seg < 1e-9, :) = [];
    c = sum(u(1:end-1,:) .* u(2:end,:), 2);
    c = min(max(c, -1), 1);
    ang = acos(c) * 180/pi;
    m.turn = mean(ang);
    m.nturn = sum(ang > 30);
else
    m.turn = 0; m.nturn = 0;
end
end
