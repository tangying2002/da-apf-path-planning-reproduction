function E = env_load(name, mapDir)
%ENV_LOAD load an obstacle map digitised from the paper figures
%   E.G  : logical grid, E.G(y,x) = true  ->  obstacle at (x,y)
%   E.D  : Euclidean distance (dm) to the nearest obstacle
if nargin < 2
    f = fileparts(mfilename('fullpath')); f = fileparts(f); f = fileparts(f); mapDir = fullfile(f, 'maps');
end
I = imread(fullfile(mapDir, [name '.png']));
G = I > 127;            % image row 1 = top (y = max)
G = flipud(G);          % now row 1 = y = 1, column = x  -> G(y,x)
G(1:2, :) = false; G(end-1:end, :) = false;
G(:, 1:2) = false; G(:, end-1:end) = false;
D = core.edt(G);
K = ones(9)/81; Db = conv2(D, K, 'same');   % smoothed field for gradients
switch name
    case 'E2'
        S = [100 250]; Tg = [450 50];
    case 'E3'
        S = [100 250]; Tg = [450 300];
    otherwise
        S = [50 50]; Tg = [450 450];
end
S  = snap_free(D, S,  6);
Tg = snap_free(D, Tg, 6);
E.name = name;
E.G = G;
E.D = D;
E.Db = Db;
E.S = S;
E.T = Tg;
E.n = size(G, 1);
end

function q = snap_free(D, q, r)
% move a point that falls on an obstacle to the nearest free cell
n = size(D,1);
x = max(1,min(n,round(q(1)))); y = max(1,min(n,round(q(2))));
if D(y,x) >= r, q = [x y]; return; end
bestd = inf; best = [x y];
for R = 1:60
    for dx = -R:R
        for dy = -R:R
            if max(abs(dx),abs(dy)) ~= R, continue; end
            xx = min(max(x+dx,1),n); yy = min(max(y+dy,1),n);
            if D(yy,xx) >= r && hypot(dx,dy) < bestd
                bestd = hypot(dx,dy); best = [xx yy];
            end
        end
    end
    if isfinite(bestd), q = best; return; end
end
q = best;
end
