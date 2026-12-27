% Experiment 1 : C-shaped trap environments (Table 1, Figs. 8-10)
clc; clear; close all;
here = fileparts(mfilename('fullpath')); addpath(here);
root = fileparts(here);
figdir = fullfile(root,'figures'); resdir = fullfile(root,'results');
if ~exist(figdir,'dir'), mkdir(figdir); end
if ~exist(resdir,'dir'), mkdir(resdir); end
envs = {'E1','E2','E3'};
N = 50;
rows = {};
store = struct();
for e = 1:numel(envs)
    E0 = core.env_load(envs{e});
    par = core.default_params();
    algs = {'APF','DAAPF'};
    for a = 1:2
        succ = 0; L = []; Tm = []; CL = [];
        for k = 1:N
            E = E0; rng(k);
            E.S = E0.S + round(3*randn(1,2));
            if a == 1
                R = core.plan_apf(E,par);
            else
                R = core.plan_daapf(E,par);
            end
            succ = succ + R.success;
            if R.success, L(end+1) = R.len; end
            Tm(end+1) = R.time; CL(end+1) = R.clear;
        end
        rows(end+1,:) = {envs{e}, algs{a}, 100*succ/N, mean(Tm), mean(L), min(L), max(L), mean(CL)};
        fprintf('%-3s %-6s success=%3.0f%%  time=%.2fs  len=%.0f dm  clr=%.1f\n', ...
            envs{e}, algs{a}, 100*succ/N, mean(Tm), mean(L), mean(CL));
        store.(envs{e}).(algs{a}) = R;
    end
    f = figure('Position',[80 80 1000 430],'Color','w');
    subplot(1,2,1); core.plot_scene(E0,{store.(envs{e}).APF.P},{'standard APF'},{[0 0 1]},[envs{e} ' : standard APF']);
    subplot(1,2,2); core.plot_scene(E0,{store.(envs{e}).DAAPF.P},{'DA-APF'},{[0 0 1]},[envs{e} ' : DA-APF']);
    saveas(f, fullfile(figdir,['fig_exp1_' envs{e} '.png'])); close(f);
end
T = cell2table(rows,'VariableNames',{'Environment','Algorithm','SuccessRate_pct','Time_s','MeanLength_dm','MinLength','MaxLength','MeanClearance'});
writetable(T, fullfile(resdir,'exp1_table1.csv'));
disp(T);
