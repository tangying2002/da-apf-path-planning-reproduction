function plot_scene(E, paths, names, colors, ttl)
%PLOT_SCENE draw the map and one or more paths (solid lines)
RGB = repmat(uint8(255*(~E.G)), [1 1 3]);
image([1 E.n], [1 E.n], RGB); axis xy; hold on;
set(gca,'YDir','normal','Layer','top');
if nargin >= 2
    for k = 1:numel(paths)
        P = paths{k};
        if isempty(P), continue; end
        plot(P(:,1), P(:,2), '-', 'Color', colors{k}, 'LineWidth', 1.4);
        plot(P(1,1), P(1,2), 'o', 'Color', colors{k}, 'MarkerSize', 4);
    end
end
plot(E.S(1), E.S(2), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
plot(E.T(1), E.T(2), 'gs', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
axis equal; axis([1 E.n 1 E.n]);
xlabel('x (dm)'); ylabel('y (dm)');
if nargin >= 5 && ~isempty(ttl), title(ttl); end
if nargin >= 4 && ~isempty(names)
    lg = names; legend(lg, 'Location', 'southoutside', 'Orientation', 'horizontal');
end
hold off;
end
