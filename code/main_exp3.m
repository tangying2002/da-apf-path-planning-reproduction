% Experiment 3 : complex environments, five algorithms (Tables 3-7)
clc; clear; close all;
here = fileparts(mfilename('fullpath')); addpath(here);
root = fileparts(here);
figdir = fullfile(root,'figures'); resdir = fullfile(root,'results');
if ~exist(figdir,'dir'), mkdir(figdir); end
if ~exist(resdir,'dir'), mkdir(resdir); end
envs = {'X1a','X2a','X3a','X4a'};
algs = {'DA-APF','B-RRT','PRM','GA','IA*'};
N = 10;
rows = {};
for e = 1:numel(envs)
    E = core.env_load(envs{e});
    f = figure('Position',[40 40 1200 700],'Color','w');
    for a = 1:numel(algs)
        succ = 0; L = []; Tm = []; CL = [];
        for k = 1:N
            par = core.default_params(); par.seed = 100*k + a;
            switch algs{a}
                case 'DA-APF', R = core.plan_daapf(E, par);
                case 'B-RRT',  R = baselines.b_rrt(E, par);
                case 'PRM',    R = baselines.prm_plan(E, par);
                case 'GA',     R = baselines.ga_plan(E, par);
                case 'IA*',    R = baselines.ia_star(E, par);
            end
            succ = succ + R.success;
            if R.success, L(end+1) = R.len; end
            Tm(end+1) = R.time; CL(end+1) = R.clear;
            if k == 1, PP = R.P; end
        end
        if isempty(L), L = NaN; end
        rows(end+1,:) = {envs{e}, algs{a}, mean(Tm), mean(L), 100*succ/N, mean(CL)};
        fprintf('%-4s %-6s time=%6.2fs len=%6.0f succ=%3.0f%% clr=%5.1f\n', envs{e}, algs{a}, mean(Tm), mean(L), 100*succ/N, mean(CL));
fid=fopen(fullfile(resdir,'progress.txt'),'a'); fprintf(fid,'%s %s %.2f %.0f %.0f\n',envs{e},algs{a},mean(Tm),mean(L),100*succ/N); fclose(fid);
        subplot(2,3,a); core.plot_scene(E,{PP},{algs{a}},{[0 0 1]},[envs{e} ' : ' algs{a}]);
    end
    saveas(f, fullfile(figdir,['fig_exp3_' envs{e} '.png'])); close(f);
end
T = cell2table(rows,'VariableNames',{'Environment','Algorithm','Time_s','PathLength_dm','SuccessRate_pct','Clearance_dm'});
writetable(T, fullfile(resdir,'exp3_tables3to6.csv')); disp(T);
rowsI = {};
for e = 1:numel(envs)
    idx = strcmp(T.Environment, envs{e});
    sub = T(idx,:);
    vb = sub(strcmp(sub.Algorithm,'DA-APF'),:);
    qi = vb.Time_s*0.25 + vb.PathLength_dm*0.25 - vb.SuccessRate_pct*0.5;
    vals = [];
    for a = 1:numel(algs)
        v = sub(a,:);
        vals(end+1) = (v.Time_s*0.25 + v.PathLength_dm*0.25 - v.SuccessRate_pct*0.5)/qi;
    end
    rowsI(end+1,:) = [{envs{e}}, num2cell(vals)];
end
TI = cell2table(rowsI,'VariableNames',[{'Environment'}, algs]);
writetable(TI, fullfile(resdir,'exp3_table7_index.csv')); disp(TI);
