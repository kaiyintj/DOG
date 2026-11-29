# G4.0 执行指令：自相关校正序贯检验（SPRT）、双层空间实例记忆、非参数分位数校准与 5 类受控评测（2026-11-22）

分支沿用 `g3-verify`，以 G3.9 D 的运行代码为基础。只做本文列出的工作，不做额外的测试和防御性加固。README 只记录数据，不写结论。

本批面向 CCC / ICARM / RCAR 论文定稿，将原本的启发式工程状态机严格形式化为具备**三大可泛化理论与记忆/学习支撑**的方法框架：
1. **统计决策理论支撑**：**自相关校正的瓦尔德序贯概率比检验（Autocorrelation-Corrected Wald's SPRT）**——结合有效样本量（Effective Sample Size, $N_{\text{eff}}$）与视图内次序统计量 $m^{(4:6)}$，用双阈值三区间 $[\tau_{\text{low}}, \tau_{\text{high}}]$ 最优停时理论平衡误接受风险、无目标发布（No-goal）与期望验证耗时；
2. **显式记忆机制支撑**：**三维实例锚定的双层空间情景与负向抑制记忆（Dual-Layer Object-Centric Spatial-Episodic & Inhibitory Memory）**——探索时零 V2 成本被动写入远距关键帧情景记忆，在 SPRT 延缓区或 `spin_aborted` 时按几何去相关惰性回溯；在跌破下界 $\tau_{\text{low}}$ 时触发长期负向抑制记忆，消除重复验证；
3. **非参数学习与风险校准支撑**：**基于奈曼-皮尔逊 / 保形风险控制的非参数分位数阈值校准（Distribution-Free Quantile Risk Calibration）**——在校准集上由闭式经验分位数直接学出 $(\hat{\tau}_{\text{low}}, \hat{\tau}_{\text{high}})$，并通过**留一实例交叉验证（Leave-One-Instance-Out, LOIO）**与 7 维几何/外观监督分类器对比，证明一维语义竞争分位数校准在未见 3D 家具资产上的跨分布泛化优势。

同时，在受控视点实验中将评测类别从 2 类扩展到 **5 类（`chair`、`table`、`sofa`、`bed`、`shelf`）**。

本批分 3 段。A 和 B 互不依赖，可以并行（若优先验证核心方法论与消融表，可**先只跑纯离线的 B 段**）。**A、B 各自结束后停下提交报告；C 只有在审核放行后才开始。**

输出目录：`indoor_benchmark_runs/aws_small_house/20261122_G4.0_两阶段去相关信念与五类评测/`

先把 `verification.py` 的 `DEFAULT_VERIFICATION_PARTITION` 改回 `'P0'`，写进 `code.diff`。以下基础参数保持不变：V0（9 词）/ V2（155 词）权重、τ=0.5、每视图 6 帧、中心点匹配、25° 免转身、G3.8 的 Nav2 参数与接近点生成、成功合同（1.5 m）、错发布规则、v5 接触审计。

## 数据使用限制

- 开发与校准数据：原场景（G2h、G3.4 B、G3.6 和 G3.8 的 original 回合）以及 G3.9 C 的校准布局 c1–c3。
- G3.6、G3.8、G3.9 D 的 v4–v6 回合**不得**用于本批任何阈值选择或调参。
- C 段的第四次留出在正式矩阵跑完之前不得查看结果，冒烟除外。

---

## A. 5 类查询 × 相机高度与距离受控评测（回应“只有 chair/table 两类”与“低视角机制”）

目的：在不改动闭环导航矩阵的前提下，把受控视点与校准评测从 2 类（`chair`、`table`）扩展到 V0 词表覆盖的 **5 类室内家具（`chair`、`table`、`sofa`、`bed`、`shelf`）**，同时补齐 0.36 m 与 0.88 m 相机高度对照。

### A1. 5 类目标与易混物登记

在原场景及 c1、c2、c3 四个布局中，登记以下 5 类真目标与对应易混物（坐标与 visual AABB 从世界 SDF 提取并写入 `A_five_class/manifest_5class.yaml`）：

1. `chair`：8 把真椅子（`ChairA_01_001..005`、`ChairD_01_001..003`）；易混物为 c1–c3 的 3 个长椅（`AirportBench`、`FoodCourtBenchShort`、`OutsideBench`）。
2. `table`：4 张真桌子（`KitchenTable_01_001`、`CoffeeTable_01_001`、`BalconyTable_01_001`、`ReadingDesk_01_001`）；易混物为 `TVCabinet_01_001` 及 c1–c3 的 `TVStand`、`WhiteCabinet`、`Drawer`。
3. `sofa`：真目标 `SofaC_01_001`；同场景易混对照为 `Bed_01_001`、长椅及 `ChairD`。
4. `bed`：真目标 `Bed_01_001`；同场景易混对照为 `SofaC_01_001`、`CoffeeTable_01_001`、`NightStand_01_001..002`。
5. `shelf`：真目标 `ShoeRack_01_001`（原场景鞋架/层架）及 c1–c3/G3.5 资产中的 `Bookshelf`、`SquareShelf`（若布局中未放置，可在独立相机采集时按 c1–c3 空位补采 `Bookshelf` 和 `SquareShelf` 各 1 个实例）；易混对照为 `KitchenCabinet_01_001`、`Wardrobe_01_001`、`TVCabinet_01_001`。

### A2. V0 与 V2 的 5 类 P0 映射（仅用于评测与候选匹配，不重训模型）

- V0 9 词映射：`chair`→`chair`；`{table, coffee table, dining table, desk}`→`table`；`sofa`→`sofa`；`bed`→`bed`；`shelf`→`shelf`。
- V2 155 词的 P0 目标组 $T(q)$：
  - `chair`：`{chair}`
  - `table`：`{table, coffee table, cocktail table, dining table, desk}`（保持现有 P0 4 词以与前文严格对齐，同时单列加入 `coffee table, cocktail table` 的对照）
  - `sofa`：`{sofa, couch, lounge}`
  - `bed`：`{bed}`
  - `shelf`：`{shelf, bookcase}`

### A3. 采集与离线重放

- 复用 G3.9 C 已采集的 3,942 帧及 `pred/*_V0.jsonl`、`pred/*_V2.jsonl`：对已在画面中的 `SofaC_01_001`、`Bed_01_001`、`ShoeRack_01_001` 等直接重投影其 GT visual AABB 计算视点判定。
- 补采：对原场景和 c1–c3 中尚未按 8 方位 × 距离（1.0、1.5、2.5、3.5、4.5 m）覆盖的 `sofa`、`bed`、`shelf` 真目标，以及配对的 **0.36 m 与 0.88 m** 相机高度视点，用独立相机补采并跑 V0/V2。
- 汇总表：
  1. **5 类汇总表**：按 5 个查询类别分别报告真目标与易混物的 V0 检出率、单帧 V2 接受率、6 帧次序统计量（$m^{(4:6)}$）接受率及得分差分布。
  2. **高度 × 距离机制表**：按 类别 × 高度（0.36 m vs 0.88 m）× 距离 汇总检出率、接受率与上下边截断率。
- 输出：`A_five_class/viewpoints_5class.csv`、`A_five_class/summary_by_class.csv`、`A_five_class/summary_height_distance.csv`、`A_five_class/README.md`。

**停点 A：提交 A 段全部输出。**

---

## B. 三大理论与记忆/校准机制的形式化与开发集离线消融（纯离线，无需开仿真）

目的：把现有状态机形式化并升级为**“自相关校正的序贯概率比检验（Decorrelated Wald's SPRT，方向 1）+ 三维实例锚定的双层空间情景与抑制记忆（Object-Centric Spatial-Episodic & Inhibitory Memory，方向 3）+ 非参数分位数风险校准（Distribution-Free Quantile Risk Calibration）”**，在开发集（G3.4 B + G3.6/G3.8 original + G3.9 C）上完成完整离线消融与理论验证。

### B1. 形式化理论、记忆与校准定义（供论文 Method 节直接采用）

#### 1. 有效样本量校正与视图级次序统计量（Effective Sample Size & Order-Statistic View Evidence）
对候选 3D 实例 $\mathcal{O}_i$ 的第 $k$ 个观测视图 $V_{i,k}$（机器人位姿 $p_k = (x_k, y_k, \psi_k)$，连续采集 $N=6$ 帧），设第 $t$ 帧的大词表竞争得分差为：
$$m_{i,k}^{(t)} = \max_{c \in T(q)} s_t(c) - \max_{c \in \mathcal{W} \setminus T(q)} s_t(c)$$
（当该帧无满足中心点/IoU 约束的 V2 检测框时记 $m_{i,k}^{(t)} = -1$）。

由于原地静止连拍时帧间组内自相关系数高达 $\rho \approx 0.95$，由自相关序列的**有效样本量公式（Kish's Effective Sample Size, ESS）**：
$$N_{\text{eff}} = \frac{N}{1 + (N - 1)\rho} = \frac{6}{1 + 5 \times 0.95} \approx 1.04 \approx 1$$
可知原地连续 6 帧仅携带约 $1$ 个独立视角的有效样本量。若按传统独立同分布（i.i.d.）假设对逐帧对数几率直接累加（如 $B_t = B_{t-1} + \ell_t$），会产生约 **$6\times$ 的伪置信度膨胀（False Confidence Inflation）**。因此，本文将视图内的 $N=6$ 帧压缩为单一鲁棒观测统计量——**第 4 大次序统计量（Order Statistic）**：
$$S(V_{i,k}) = m_{i,k}^{(4:6)}$$
（注：$S(V_{i,k}) \ge \tau$ 与“至少 4/6 帧 $m \ge \tau$”在数学上严格等价，且绝不在同一位姿内重复累加信念。）

#### 2. 三维实例锚定的双层空间记忆机制（Dual-Layer Object-Centric Spatial Memory）
在 LiDAR 语义地图中，每个 3D 候选实例锚点 $\mathcal{O}_i$ 绑定双层持久化空间记忆 $\mathcal{M}_i = (\mathcal{M}_i^{\text{epi}}, \mathcal{M}_i^{\text{bel}})$：

- **第一层：被动编码、按需惰性检索的空间情景记忆（Pose-Indexed Episodic View Memory $\mathcal{M}_i^{\text{epi}}$）**
  - **无感被动编码（Passive Episodic Encoding）**：探索过程中仅运行轻量级前端 V0（9 词），大词表验证器 V2（155 词）休眠。系统以**零额外 V2 推理成本**，将路过时满足完整视场距离约束（距实例质心 $d \ge 2.5\text{ m}$）的元组 $(p_t, I_t^{\text{RGB}}, b_{i,t}^{\text{proj}})$ 被动写入环形情景记忆槽 $\mathcal{M}_i^{\text{epi}}$。
  - **几何去相关惰性检索（Geometry-Decorrelated Lazy Retrieval）**：仅当后续对该实例的原地初筛落入模糊延缓区或因 `spin_aborted` / 近景截断丢失证据时，才唤醒 $\mathcal{M}_i^{\text{epi}}$，按**最远点空间去相关准则**（采样位姿间距 $\ge 0.5\text{ m}$）检索最多 6 张历史关键帧组成去相关历史视图 $V_{i,\text{hist}}$，惰性调用 V2 计算 $S(V_{i,\text{hist}})$。
- **第二层：带空间新颖度门控的语义信念与负向抑制记忆（Semantic Belief & Inhibitory Memory $\mathcal{M}_i^{\text{bel}}$）**
  - 维护状态 $\mathcal{M}_i^{\text{bel}} = (B_{i,k}, \mathcal{P}_{i,\text{visited}}, z_i)$，其中 $\mathcal{P}_{i,\text{visited}} = \{(x_j, y_j, \alpha_j)\}_{j=1}^{k-1}$ 为已采纳视图的位姿与相对实例质心观测方位角记忆，$z_i \in \{\text{ACTIVE}, \text{COMMITTED}, \text{INHIBITED}\}$ 为实例记忆状态。
  - **视角去相关门控（Viewpoint-Decorrelation Gate，方向 3）**：新视图 $V_{i,k}$ 只有相对已访视角记忆 $\mathcal{P}_{i,\text{visited}}$ 满足以下空间或方位角新颖度条件之一时，才被接纳为有效独立证据（$\mathcal{I}_{\text{decorr}} = 1$，使累积有效样本量 $N_{\text{eff}}$ 真正增加 1）：
    $$\min_{j < k} \| (x_k, y_k) - (x_j, y_j) \|_2 \ge \Delta d \quad (\Delta d = 1.0\text{ m}) \quad \text{或} \quad \min_{j < k} |\alpha_k - \alpha_j| \ge \Delta \alpha \quad (\Delta \alpha = 20^\circ)$$

#### 3. 自相关校正的瓦尔德序贯概率比检验（Autocorrelation-Corrected Wald's SPRT，方向 1 + 方向 3）
检验零假设 $H_0$（实例 $\mathcal{O}_i$ 为同级易混物或背景）与备择假设 $H_1$（实例 $\mathcal{O}_i$ 为目标类 $q$）。根据 **Wald's SPRT 最优停时定理**，在给定误接受风险 $\alpha$ 与误拒绝风险 $\beta$ 下，最小化期望验证耗时的决策策略为双阈值三区间规则 $[\tau_{\text{low}}, \tau_{\text{high}}]$（累积信念更新对比最大值融合 $B_{i,k} = \max_{1 \le j \le k} S(V_{i,j})$ 与均值对数几率融合 $B_{i,k} = \frac{1}{k}\sum_{j=1}^k S(V_{i,j})$）：

- **第一阶段（原地快速初筛，$k=1$）**：
  - **高置信提交区（$S(V_{i,1}) \ge \tau_{\text{high}}$，$\tau_{\text{high}} = -0.10$）**：停止采样，接受 $H_1$（$z_i \leftarrow \text{COMMITTED}$，立即发布导航目标）。
  - **高置信否决与负向抑制区（$-\infty < S(V_{i,1}) \le \tau_{\text{low}}$，$\tau_{\text{low}} = -0.35$）**：目标被竞争类（如 `buffet, counter, sideboard`）强压制，停止采样，接受 $H_0$，**立即激活长期负向抑制记忆（$z_i \leftarrow \text{INHIBITED}$）**，整局不再对该实例发起第二次视图或后续重验。
  - **SPRT 延缓采样区（$\tau_{\text{low}} < S(V_{i,1}) < \tau_{\text{high}}$，或 V0 未命中 / `spin_aborted` 导致 `NO_EVIDENCE`）**：触发**第二阶段去相关证据补验**。
- **第二阶段（去相关证据补验）**：
  - **子路 2a（唤醒空间情景记忆 $\mathcal{M}_i^{\text{epi}}$）**：当第一阶段因 `spin_aborted` 或近距离截断返回 `NO_EVIDENCE` / 模糊分时，首先从 $\mathcal{M}_i^{\text{epi}}$ 中按距离 $\ge 2.5\text{ m}$、采样间距 $\ge 0.5\text{ m}$ 检索去相关历史关键帧视图 $V_{i,\text{hist}}$。若 $S(V_{i,\text{hist}}) \ge \tau_{\text{high}}$ 则直接 `ACCEPT`（$z_i \leftarrow \text{COMMITTED}$）；若 $S(V_{i,\text{hist}}) \le \tau_{\text{low}}$ 则直接 `REJECT` 并写入负向抑制记忆（$z_i \leftarrow \text{INHIBITED}$）。
  - **子路 2b（探索位移去相关后的第二访次融合）**：若历史关键帧不足 3 张或 $S(V_{i,\text{hist}}) \in (\tau_{\text{low}}, \tau_{\text{high}})$，则由视角去相关门控（$\Delta d = 1.0\text{ m}$）挂起，待机器人在后续探索中移动到新位姿后获取第二访次去相关视图 $V_{i,2}$，按累积信念 $B_{i,2} \ge \tau_{\text{high}}$ 做最终停时裁决。

#### 4. 非参数分位数风险校准与留一实例（LOIO）泛化机制（Distribution-Free Quantile Risk Calibration）
双阈值 $(\hat{\tau}_{\text{low}}, \hat{\tau}_{\text{high}})$ 由校准集 $\mathcal{D}_{\text{cal}} = \mathcal{D}_{\text{cal}}^+ \cup \mathcal{D}_{\text{cal}}^-$ 上的**奈曼-皮尔逊 / 保形风险控制经验分位数闭式解（Closed-Form Empirical Quantile Learning）**确定：给定易混物误接受风险上限 $\alpha$ 与真目标早停误杀风险上限 $\beta$，
$$\hat{\tau}_{\text{high}}(\alpha) = \inf \left\{ \tau \in \mathbb{R} : \frac{1}{|\mathcal{D}_{\text{cal}}^-|} \sum_{V \in \mathcal{D}_{\text{cal}}^-} \mathbb{I}\big(S(V) \ge \tau\big) \le \alpha \right\}$$
$$\hat{\tau}_{\text{low}}(\beta) = \sup \left\{ \tau \in \mathbb{R} : \frac{1}{|\mathcal{D}_{\text{cal}}^+|} \sum_{V \in \mathcal{D}_{\text{cal}}^+} \mathbb{I}\big(S(V) \le \tau\big) \le \beta \right\}$$
在校准集上设定 $\alpha \approx 0.07, \beta = 0$（零真目标早停误杀），闭式求得 $\hat{\tau}_{\text{high}} = -0.10, \hat{\tau}_{\text{low}} = -0.35$，冻结后直接用于留出集。

### B2. 开发集离线评估内容与必出表格

在 G3.4 B（121 个事件）、G3.6 + G3.8 原场景（40 条 static 开发回合，含全部 `verify.jsonl`、`frames.jsonl` 和 48 次 `spin_aborted`）以及 G3.9 C 校准集上离线运行，输出以下三份核心实证表：

1. **表 B-1：自相关有效样本量与 SPRT + 双层空间记忆五项消融表（`B_two_stage_belief/dev_ablation.csv`）**
   首先计算并报告原地 6 帧序列的实测帧间相关系数 $\rho$ 与有效样本量 $N_{\text{eff}}$，然后对比以下 6 个消融项：
   - `Naive-Frame-Accum (i.i.d. Log-Odds)`：忽略自相关（假定 6 帧独立累加对数几率），量化其引起的伪置信膨胀与易混物误接受上升。
   - `Static-Single`：仅原地单次视图次序统计量 $S(V_{i,1}) \ge -0.10$（1-view，无重访）。
   - `Static-P0 (Baseline)`：现行固定 2 次视图（不对 $\le \tau_{\text{low}}$ 触发负向抑制记忆，无情景记忆历史帧回溯）。
   - `Dir1-SPRT (Early-Inhibition)`：加入 SPRT 三区间边界 $(\hat{\tau}_{\text{low}}=-0.35, \hat{\tau}_{\text{high}}=-0.10)$ 与负向抑制记忆，统计在不损失任何真目标接受率（$\beta = 0$）的前提下，早停抑制了多少比例的易混物（如 `12/15` 实例），并节省了多少次后续无效重验动作与仿真耗时（如 25 次重验、111.5 仿真秒）。
   - `Dir3-Belief (Max vs. Mean Log-Odds)`：在 SPRT 延缓带 $(-0.35, -0.10)$ 触发的去相关第二访次上，对比 $\max(S_1, S_2)$ 与均值融合 $\frac{1}{2}(S_1 + S_2)$ 对真目标和易混物的接受率。
   - `Dir1+3 Full (SPRT + Episodic & Inhibitory Memory)`：加入子路 2a（`spin_aborted` / `NO_EVIDENCE` 时唤醒空间情景记忆 $\mathcal{M}_i^{\text{epi}}$ 检索 $\ge 2.5\text{ m}$ 去相关历史关键帧），统计真目标救回数、易混物直接抑制数与节省的冷却重试次数。

2. **表 B-2：空间情景记忆救回 `spin_aborted` 明细表（`B_two_stage_belief/spin_abort_recovery.csv`）**
   对开发集 `static` 回合中的 48 次 `spin_aborted` 事件逐条统计：情景记忆 $\mathcal{M}_i^{\text{epi}}$ 中满足 $d \ge 2.5\text{ m}$ 的历史关键帧可用率、检索后的次序统计量得分 $S(V_{i,\text{hist}})$、转化为直接 `ACCEPT`（真目标救回）、直接 `INHIBITED`（易混物早停否决）和继续延缓的分布。

3. **表 B-3：非参数分位数风险校准 vs. 多特征监督分类器的留一实例（LOIO）泛化对比表（`B_two_stage_belief/calibration_vs_loio.csv`）**
   复用第二轮调研特征（3D 框尺寸、距离、帧命中率、目标得分、竞争得分等 7 维特征），正式输出**一维非参数分位数风险校准（VC 维 = 1）**与 **7 维 L2 逻辑回归监督门控**在以下两种评估协议下的对比：
   - **同分布 5 折交叉验证（In-Distribution 5-Fold CV）** vs. **留一实例交叉验证（Leave-One-Instance-Out, LOIO，测试集为训练未见的 3D 家具资产）**；
   - 对比指标：真目标接受率（Chair / Table）、未见易混物（TVCabinet / Bench）误接受率（展示监督学习在 LOIO 下从 `1/44` 崩塌至 `35/44`，而一维分位数校准稳定在 `3/44`），以及不同风险预算 $\alpha \in \{0.05, 0.07, 0.10\}, \beta \in \{0, 0.05\}$ 下经验分位数 $(\hat{\tau}_{\text{low}}, \hat{\tau}_{\text{high}})$ 的校准曲线。

输出：`B_two_stage_belief/dev_ablation.csv`、`B_two_stage_belief/spin_abort_recovery.csv`、`B_two_stage_belief/calibration_vs_loio.csv`、`B_two_stage_belief/README.md`。

**停点 B：提交 B 段全部输出。**

---

## C. 第四次留出闭环（已终止：经 A、B 审核后决定不执行）

> **2026-11-22 审核决定**：A、B 两段已完成。B 段离线消融表明 `Dir1+3 Full` 与现行 `Static-P0` 总接受率完全一致（真目标 `361/636`、易混物 `4/162`），48 次 `spin_aborted` 历史回溯仅救回 1 次真目标却误抑制 2 次真目标，且低界 $\tau_{\text{low}}=-0.35$ 在 G3.9C 上会误抑制 23.7%（`42/177`）的真桌子视点。因此**正式终止 C 段闭环**，代码保留 `DEFAULT_VERIFICATION_PARTITION = 'P0'`，直接采用 A 段与 B 段实测表进入论文定稿。详见 [主创新点决策记录](DOG_MAIN_INNOVATION_DECISION_20261113.md)。

在 A、B 审核通过后，将 `Dir1+3 Full`（自相关校正 SPRT 三区间决策：$\hat{\tau}_{\text{low}}=-0.35$ 负向抑制记忆早停 + 模糊/转身中止时唤醒空间情景记忆检索 $\ge 2.5\text{ m}$ 去相关历史关键帧 + $\Delta d \ge 1.0\text{ m}$ 第二访次去相关信念更新）写入 `task_manager.py` 与 `detector.py`（命名为验证策略 `adaptive_belief`）。

- 对比臂：
  - `none`：直接发布。
  - `static`：现行 P0 基线。
  - `adaptive_belief`：方向 1 + 方向 3 完整策略（SPRT + 双层空间情景与抑制记忆）。
- 冒烟：v4 的 `table_rule_start_1` 与 `chair_rule_start_1` 各跑一次 `adaptive_belief`，种子 97，只用于验证代码与日志记录。

| 集合 | 世界 | 起点 | 种子 | 臂 | 回合数 |
|---|---|---|---|---|---|
| 第四次留出 | v4、v5、v6 | 4 个正式起点 | **97、107、117** | `none`、`static`、`adaptive_belief` | 108 |

- 额外记录指标：每回合负向抑制记忆早停次数（$S \le \hat{\tau}_{\text{low}}$）、空间情景记忆历史帧救回/否决次数、累计验证耗时（仿真秒）、无发布（No-goal）回合数、错发布回合数、任务成功率。
- 输出目录：`20261122_G4.0_两阶段去相关信念与五类评测/C_heldout4/`
