% Experiment 2 : stochastic multi-obstacle environment (Table 2, Fig. 11)
clc; clear; close all;
here = fileparts(mfilename('fullpath')); addpath(here);
root = fileparts(here);
figdir = fullfile(root,'figures'); resdir = fullfile(root,'results');
if ~exist(figdir,'dir'), mkdir(figdir); end
if ~exist(resdir,'dir'), mkdir(resdir); end
cache = fullfile(resdir,'exp2_maps.mat');
if exist(cache,'file')
    load(cache,'maps');
else
    maps = cell(1,10);
    for k = 1:10, maps{k} = exp2_env(100+k); fprintf('map %d built\n',k); end
    save(cache,'maps');
end

steps = [1.5 0.75];
f = figure('Position',[80 80 1000 430],'Color','w');
for k = 1:2
    E = maps{1};
    par = core.default_params();
    par.step = steps(k); par.goalTol = 3; par.radius = 2;
    R = core.plan_daapf(E,par);
    subplot(1,2,k); core.plot_scene(E,{R.P},{'DA-APF'},{[0 0 1]},sprintf('step = %.2f dm',par.step));
    fprintf('step %.2f : success=%d len=%.0f\n',par.step,R.success,R.len);
end
saveas(f, fullfile(figdir,'fig_exp2_step.png')); close(f);

T0s = [10000 5000]; alphas = [0.98 0.97 0.96 0.95 0.94];
rows = {};
for i = 1:numel(T0s)
    for j = 1:numel(alphas)
        succ = 0; Ls = [];
        for k = 1:numel(maps)
            par = core.default_params();
            par.T0 = T0s(i); par.alpha = alphas(j);
            par.step = 1.5; par.goalTol = 3; par.radius = 2;
            R = core.plan_daapf(maps{k},par);
            succ = succ + R.success; Ls(end+1) = R.len;
        end
        rows(end+1,:) = {T0s(i), alphas(j), 100*succ/numel(maps), mean(Ls)};
        fprintf('T0=%5d alpha=%.2f  succ=%3.0f%%  len=%.0f\n',T0s(i),alphas(j),100*succ/numel(maps),mean(Ls));
    end
end
T = cell2table(rows,'VariableNames',{'T0','alpha','SuccessRate_pct','MeanLength_dm'});
writetable(T, fullfile(resdir,'exp2_table2.csv')); disp(T);
