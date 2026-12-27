# DA-APF 机器人路径规划复现

论文：Wu Z., Dai J., Jiang B., Karimi H.R. Robot path planning based on artificial potential field with deterministic annealing. ISA Transactions, 2023, 138: 74–87. DOI: 10.1016/j.isatra.2023.02.018

可视化页面：https://tangying2002.github.io/da-apf-path-planning-reproduction/

本仓库为该论文的 MATLAB 复现（MATLAB R2022b，纯 MATLAB，无工具箱依赖），包含复现代码、地图、实验结果、图表与可视化页面。

## 目录

| 目录 | 内容 |
|---|---|
| `code/` | 复现代码：`+core/`（DA-APF、标准 APF、EDT、平滑等）、`+baselines/`（B-RRT、PRM、GA、IA*）、`main_exp1/2/3.m`、`main_exp_more.m`（扩大样本量的实验） |
| `maps/` | 由图 8–15 数字化得到的 500×500 dm 地图（E1–E3、X1a–X4a 等） |
| `results/` | 实验结果 CSV 与逐次数据（含 n=200、n=30 版） |
| `figures/` | 复现图（图 8–15）、温度曲线、可视化预览 |
| `docs/` | 复现报告、对比算法失败原因与弱点分析 |
| `viz/` | 交互式可视化（单文件 HTML）；`index.html` 为同内容的入口页 |

## 运行

```matlab
cd code
main_exp1        % 实验一：陷阱环境 E1–E3，各 50 次
main_exp2        % 实验二：随机 50 障碍环境，10 张图 × (T0, α)
main_exp3        % 实验三：复杂环境 X1a–X4a，五算法 × 10 次
main_exp_more    % 扩大样本量：exp1→200 次、exp3→30 次、exp3 起点微扰 30 次、exp2→30 张图
```

## 参数

`xi=1, eta=3, sigma0=100, rho0=50, T0=10000, alpha=0.98, step=2, radius=4`（见 `code/+core/default_params.m`）
`kRep=6e6`（由原文图 8(a) 的力平衡点标定），`useSensor=1`（五测距传感器模型）

## 主要结果

### 实验一（陷阱环境，N = 200）

| 环境 | 标准 APF | DA-APF |
|---|---|---|
| E1 | 200/200 | 200/200 |
| E2 | 0/200 | 200/200 |
| E3 | 0/200 | 200/200 |

200/200 的 95% 置信区间为 [98.2%, 100%]，0/200 为 [0%, 1.8%]，Fisher p ≈ 7×10⁻¹³。

### 实验三（复杂环境，N = 30）

| 环境 | DA-APF | B-RRT | PRM | GA | IA* |
|---|---|---|---|---|---|
| X1a | 30/30 | 30/30 | 30/30 | 30/30 | 30/30 |
| X2a | 30/30 | 30/30 | 24/30 | 30/30 | 30/30 |
| X3a | 30/30 | 3/30 | 17/30 | 30/30 | 30/30 |
| X4a | 30/30 | 30/30 | 29/30 | 30/30 | 30/30 |

路径长度（dm，DA-APF / B-RRT / PRM / GA / IA*）：
X1a 625 / 618 / 627 / 716 / 716；X2a 730 / 807 / 871 / 780 / 780；X3a 829 / 1257 / 1091 / 888 / 888；X4a 597 / 616 / 653 / 657 / 657。

显著性（Fisher 精确检验 / Welch t 检验）：X3a 上 DA-APF 优于 B-RRT（p = 9×10⁻¹⁴）和 PRM（p = 4.6×10⁻⁵）；X2a 上优于 PRM（p = 0.024）；X1a 上 DA-APF 比 B-RRT 长 7.1 dm（p = 0.029）。

### 实验二（随机 50 障碍环境，30 张图）

10 组 (T0, α) 的成功率均为 29/30 = 96.7%（CI [82.8%, 99.9%]），失败均发生在同一张图；α 敏感性未复现（见下节）。

## 复现范围与差异

- 已复现：图 8–15 的环境与路径图；原文表 1（实验一）、原文表 3–7（实验三）；步长不敏感；E2、E3 中标准 APF 卡死。
- 未复现：式 (18) 的熵项与共轭梯度求解（原文未给出可实现细节）；原文表 2 的 α 敏感性。
- 差异：
  - 标准 APF 在 E1 上为 100%（原文 0%），E1 的陷阱弱于原文；
  - 斥力项做了数值标定：`kRep = 6e6`、`rho0 = 50`（原文 30）；
  - 实现为“2.5 dm 栅格 + 温度加权代价 + Dijkstra 全局最短路”，不是原文的在线 APF 动力学，因此 α 不敏感；
  - GA 以 IA* 的解为初值，结果与 IA* 相同（仅作流程演示）。
- 不足：见 `docs/对比算法失败原因与DA-APF弱点分析.docx`。

## 文档

| 文件 | 说明 |
|---|---|
| `docs/复现报告.docx` | 复现报告 |
| `docs/对比算法失败原因与DA-APF弱点分析.docx` | 对比算法失败原因、DA-APF 成功率与不足、样本量与统计检验 |

## 数据文件

- `results/exp1_table1.csv`（50 次）、`exp1_table1_n200.csv`（200 次）
- `results/exp2_table2.csv`（10 张图）、`exp2_table2_n30.csv`、`exp2_runs_n30.csv`（30 张图）
- `results/exp3_tables3to6.csv`、`exp3_table7_index.csv`（10 次）、`exp3_runs_n30.csv`、`exp3_jitter_runs_n30.csv`（30 次）
- `results/exp3_runs_per_run.csv`（10 次版逐次数据）
- `results/path_*.csv` 各环境路径点
- 注：`exp2_maps.mat` 未上传（12 MB），可用 `exp2_env(100+k)`（k=1..10）重新生成；30 张图版用 k=1..30。

## 引用

```bibtex
@article{wu2023daapf,
  title   = {Robot path planning based on artificial potential field with deterministic annealing},
  author  = {Wu, Zhenhua and Dai, Jiyang and Jiang, Baoping and Karimi, Hamid Reza},
  journal = {ISA Transactions},
  volume  = {138},
  pages   = {74--87},
  year    = {2023},
  doi     = {10.1016/j.isatra.2023.02.018}
}
```

## 说明

- 原文 PDF 未随仓库上传，请通过 DOI 获取（开放获取）。
- 本仓库为课程作业的学习性复现，代码与文档仅供学习交流。
