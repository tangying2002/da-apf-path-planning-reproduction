% render_anim_x.m  render DA-APF trajectory GIFs for X1a / X3a / X4a (start -> goal)
here = fileparts(mfilename('fullpath')); addpath(here);
root = fileparts(here);
mapDir  = fullfile(root,'maps');
figDir  = fullfile(root,'figures');
if ~exist(figDir,'dir'), mkdir(figDir); end

cases = {'X1a','X3a','X4a'};
for c = 1:numel(cases)
    name = cases{c};
    E = core.env_load(name, mapDir);
    P = core.default_params();
    R = core.plan_daapf(E, P);
    fprintf('%s success=%d len=%.0f clear=%.1f\n', name, R.success, R.len, R.clear);
    Q = core.resample_path(R.P, 2.0);
    out = fullfile(figDir, ['anim_' lower(name) '.gif']);
    draw_gif(E, Q, out, 42);
end

function draw_gif(E, Q, out, nFrames)
n = E.n;
RGB = repmat(uint8(255*(~E.G)),[1 1 3]);
f = figure('Position',[80 80 560 560],'Color','w');
ax = axes('Parent',f);
N = size(Q,1);
delay = 0.12;
for k = 1:nFrames
  fr = max(2, round(k/nFrames*N));
  image(ax,[1 n],[1 n],RGB); axis(ax,'xy'); hold(ax,'on');
  plot(ax,Q(1:fr,1),Q(1:fr,2),'-','Color',[0.16 0.36 0.73],'LineWidth',1.6);
  plot(ax,Q(fr,1),Q(fr,2),'o','Color','r','MarkerFaceColor','r','MarkerSize',7);
  plot(ax,E.T(1),E.T(2),'s','Color','g','MarkerFaceColor','g','MarkerSize',8);
  axis(ax,'equal'); axis(ax,[1 n 1 n]);
  xlabel(ax,'x (dm)'); ylabel(ax,'y (dm)');
  set(ax,'Layer','top');
  frame = getframe(ax);
  [im,map] = rgb2ind(frame.cdata,256);
  if k == 1
    imwrite(im,map,out,'gif','LoopCount',Inf,'DelayTime',delay);
  else
    imwrite(im,map,out,'gif','WriteMode','append','DelayTime',delay);
  end
  hold(ax,'off');
end
close(f);
fprintf('saved %s  (%d pts, %d frames)\n', out, N, nFrames);
end
