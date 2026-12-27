% probe: run DA-APF on representative scenes, report path length & point count
here = fileparts(mfilename('fullpath'));
addpath(here);
root = fileparts(here);
mapDir = fullfile(root,'maps');
resDir = fullfile(root,'results');

E1 = core.env_load('E1', mapDir);  par = core.default_params();
R1 = core.plan_daapf(E1, par);
fprintf('E1   success=%d len=%.0f P=%dx2\n', R1.success, R1.len, size(R1.P,1));

X2 = core.env_load('X2a', mapDir);  par2 = core.default_params();
R2 = core.plan_daapf(X2, par2);
fprintf('X2a  success=%d len=%.0f P=%dx2\n', R2.success, R2.len, size(R2.P,1));

load(fullfile(resDir,'exp2_maps.mat'),'maps');
E3 = maps{1}; par3 = core.default_params(); par3.step=1.5; par3.goalTol=3; par3.radius=2;
R3 = core.plan_daapf(E3, par3);
fprintf('RND  success=%d len=%.0f P=%dx2\n', R3.success, R3.len, size(R3.P,1));
disp('--- X2a P ---'); disp(R2.P);
disp('--- RND P ---'); disp(R3.P);
