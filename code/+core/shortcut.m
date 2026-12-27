function P = shortcut(P, E, radius, ntry, rngSeed)
%SHORTCUT random line-of-sight path smoothing
if nargin < 5, rngSeed = []; end
if ~isempty(rngSeed), rng(rngSeed); end
if size(P,1) < 3, return; end
for k = 1:ntry
    i = randi(size(P,1)-1);
    j = randi([min(i+2, size(P,1)), size(P,1)]);
    if j - i < 2, continue; end
    if core.seg_free(P(i,:), P(j,:), E, radius)
        P = [P(1:i,:); P(j:end,:)];
    end
    if size(P,1) < 3, break; end
end
end
