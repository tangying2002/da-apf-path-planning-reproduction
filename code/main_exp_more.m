% main_exp_more.m  —— 加量实验（n = 200 / 30 / 30 / 30 张图）
%   1) 实验一：50 -> 200 次
%   2) 实验三：10 -> 30 次（同协议）
%   3) 实验三 + 起点 +-3 dm 微扰：30 次（同一 k 用同一抖动，配对）
%   4) 实验二：10 -> 30 张随机图
% 结果写到 ../results/*_n200.csv / *_n30.csv

% ---------- 1) exp1: 200 runs ----------
envs1 = {'E1','E2','E3'};
fid = fopen(fullfile('..','results','exp1_table1_n200.csv'),'w');
fprintf(fid,'Environment,Algorithm,SuccessRate_pct,Time_s,MeanLength_dm,MinLength,MaxLength,MeanClearance,N\n');
for e = 1:3
  E0 = core.env_load(envs1{e}); par = core.default_params();
  for a = 1:2
    succ = 0; L=[]; Tm=[]; CL=[];
    for k = 1:200
      E = E0; rng(k); E.S = E0.S + round(3*randn(1,2));
      if a==1, R = core.plan_apf(E,par); nm='APF'; else, R = core.plan_daapf(E,par); nm='DAAPF'; end
      succ = succ + R.success;
      if R.success, L(end+1)=R.len; end
      Tm(end+1)=R.time; CL(end+1)=R.clear;
    end
    if isempty(L), L=NaN; end
    fprintf(fid,'%s,%s,%.1f,%.4f,%.2f,%.2f,%.2f,%.2f,200\n', envs1{e}, nm, 100*succ/200, mean(Tm), mean(L), min(L), max(L), mean(CL));
    fprintf('exp1 %s %s succ=%d/200 len=%.1f\n', envs1{e}, nm, succ, mean(L));
  end
end
fclose(fid);

% ---------- 2) exp3: 30 runs (same protocol) ----------
envs3 = {'X1a','X2a','X3a','X4a'}; algs = {'DA-APF','B-RRT','PRM','GA','IA*'};
fid = fopen(fullfile('..','results','exp3_runs_n30.csv'),'w');
fprintf(fid,'env,alg,k,succ,len,time,clr\n');
for e = 1:4
  E = core.env_load(envs3{e});
  for a = 1:5
    for k = 1:30
      par = core.default_params(); par.seed = 100*k + a;
      switch algs{a}
        case 'DA-APF', R = core.plan_daapf(E, par);
        case 'B-RRT',  R = baselines.b_rrt(E, par);
        case 'PRM',    R = baselines.prm_plan(E, par);
        case 'GA',     R = baselines.ga_plan(E, par);
        case 'IA*',    R = baselines.ia_star(E, par);
      end
      fprintf(fid,'%s,%s,%d,%d,%.3f,%.5f,%.3f\n', envs3{e}, algs{a}, k, R.success, R.len, R.time, R.clear);
    end
  end
  fprintf('exp3 %s done\n', envs3{e});
end
fclose(fid);

% ---------- 3) exp3 + start jitter (S +-3 dm), 30 runs, paired jitter ----------
dS = zeros(30,2);
for k = 1:30, rng(7000+k); dS(k,:) = round(3*randn(1,2)); end
fid = fopen(fullfile('..','results','exp3_jitter_runs_n30.csv'),'w');
fprintf(fid,'env,alg,k,dsx,dsy,succ,len,time,clr\n');
for e = 1:4
  E0 = core.env_load(envs3{e});
  for a = 1:5
    for k = 1:30
      E = E0; E.S = E0.S + dS(k,:);
      par = core.default_params(); par.seed = 100*k + a;
      switch algs{a}
        case 'DA-APF', R = core.plan_daapf(E, par);
        case 'B-RRT',  R = baselines.b_rrt(E, par);
        case 'PRM',    R = baselines.prm_plan(E, par);
        case 'GA',     R = baselines.ga_plan(E, par);
        case 'IA*',    R = baselines.ia_star(E, par);
      end
      fprintf(fid,'%s,%s,%d,%d,%d,%d,%.3f,%.5f,%.3f\n', envs3{e}, algs{a}, k, dS(k,1), dS(k,2), R.success, R.len, R.time, R.clear);
    end
  end
  fprintf('exp3j %s done\n', envs3{e});
end
fclose(fid);

% ---------- 4) exp2: 30 random maps ----------
maps = cell(1,30);
for k = 1:30, maps{k} = exp2_env(100+k); end
save(fullfile('..','results','exp2_maps_n30.mat'),'maps');
T0s = [10000 5000]; alphas = [0.98 0.97 0.96 0.95 0.94];
fid = fopen(fullfile('..','results','exp2_runs_n30.csv'),'w');
fprintf(fid,'T0,alpha,map,succ,len\n');
fid2 = fopen(fullfile('..','results','exp2_table2_n30.csv'),'w');
fprintf(fid2,'T0,alpha,SuccessRate_pct,MeanLength_dm,N\n');
for i = 1:2
  for j = 1:5
    succ = 0; Ls = [];
    for k = 1:30
      par = core.default_params(); par.T0=T0s(i); par.alpha=alphas(j); par.step=1.5; par.goalTol=3; par.radius=2;
      R = core.plan_daapf(maps{k}, par);
      succ = succ + R.success; Ls(end+1) = R.len;
      fprintf(fid,'%d,%.2f,%d,%d,%.2f\n', T0s(i), alphas(j), k, R.success, R.len);
    end
    fprintf(fid2,'%d,%.2f,%.1f,%.2f,30\n', T0s(i), alphas(j), 100*succ/30, mean(Ls));
    fprintf('exp2 T0=%d a=%.2f succ=%d/30 len=%.1f\n', T0s(i), alphas(j), succ, mean(Ls));
  end
end
fclose(fid); fclose(fid2);
disp('ALL DONE');
