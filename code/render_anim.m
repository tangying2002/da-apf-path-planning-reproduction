% render_anim.m  render real DA-APF trajectory GIFs (start -> goal)
here = fileparts(mfilename('fullpath')); addpath(here);
root = fileparts(here);
mapDir  = fullfile(root,'maps');
resDir  = fullfile(root,'results');
figDir  = fullfile(root,'figures');
if ~exist(figDir,'dir'), mkdir(figDir); end

% 1) X2a complex environment
E1 = core.env_load('X2a', mapDir);
P1 = core.default_params();
R1 = core.plan_daapf(E1, P1);
Q1 = core.resample_path(R1.P, 2.0);
draw_gif(E1, Q1, fullfile(figDir,'anim_x2a.gif'), 42);

% 2) random dense obstacle environment
load(fullfile(resDir,'exp2_maps.mat'),'maps');
E2 = maps{1};
P2 = core.default_params(); P2.step=1.5; P2.goalTol=3; P2.radius=2;
R2 = core.plan_daapf(E2, P2);
Q2 = core.resample_path(R2.P, 2.0);
draw_gif(E2, Q2, fullfile(figDir,'anim_rnd.gif'), 42);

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
