# 离线实验指令：基于 LiDAR 3D 框的几何可观测性不确定性验证（M1）

日期：2026-11-25\
性质：**纯离线数据分析与统计脚本**（零 Gazebo 仿真、零检测器推理、不改运行时代码、不做 git 提交）。

---

## 1. 背景与目标

参考 RefBeliefMap（arXiv:2610.15375）“区分目标信念与观测不确定性”的思路，结合本系统已有的 LiDAR 3D 实例包围盒（AABB）与相机几何参数，离线检验以下两个问题：

1. **解析几何边界与实测退化的吻合度**：仅用针孔相机几何（相机高度 $h_{\text{cam}}$、垂直视场角 $\text{VFOV}$、水平距离 $d$、目标 3D AABB 顶高 $z_{\max}$），不拟合任何参数，能否准确预测 `G4.0 A` 中 0.36 m vs. 0.88 m 在不同距离与类别上的截断和接受率衰减？
2. **几何不确定性对“真目标误拒”的区分与“抑制过早拉黑”的效果**：将视点按零参数几何规则划分为 `geo_verifiable`（几何可验）与 `geo_uncertain`（几何退化/高不确定），检验：
   - 退化区与可验区的真目标漏拒率、强负分占比差异；
   - 若对落入 `geo_uncertain` 的视点**不计入感知拉黑计数**（仅视作非感知失败进入冷却换视角），在多视角实例回放中能挽回多少真目标、同时会给易混物带来多少额外误接受；
   - 已有闭环批次（G3.6 / G3.8 / G3.9 D）中，`static` 臂实际发生过多少次真目标感知拉黑。

---

## 2. 严格约束

1. **只读既有数据**：不得启动 Gazebo，不得重跑 YOLO-World / V2 检测器，不得修改 `src/semantic_mapping/semantic_mapping/` 下任何运行时代码。
2. **零参数拟合**：几何边界公式不得在任何数据上拟合阈值或回归权重；所有参数来自传感器配置或预设固定网格。
3. **不新增无关检查或脚手架**：脚本只完成下述 4 张结果表和 1 份 `README.md`，不做额外防御性封装。
4. **不做 git 提交**；所有产出写入独立实验目录。

---

## 3. 只读输入数据与相机参数

### 3.1 相机参数（来自 `src/unitree-go2-ros2/robots/descriptions/go2_description/xacro/robot.xacro`）
- 水平视场角 $\text{HFOV} = 1.2217\text{ rad}$（$70.0^\circ$）
- 图像分辨率 $W = 640,\; H = 480$
- 安装俯仰角 $\alpha = 0^\circ$
- 由此推导的垂直视场角：
  $$\text{VFOV} = 2\arctan\!\left(\frac{H}{W}\tan\!\left(\frac{\text{HFOV}}{2}\right)\right) \approx 0.9600\text{ rad}\;(55.0^\circ)$$
  （半角 $\text{VFOV}/2 \approx 27.5^\circ$，$\tan(\text{VFOV}/2) \approx 0.5206$）

### 3.2 离线数据集
1. **G4.0 A（双高度配对 + 5 类受控评测）**：
   - 目录：`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261122_G4.0_两阶段去相关信念与五类评测/A_five_class/`
   - `viewpoints_5class.csv`（含 `cohort, layout, view_id, query, role, instance, asset, height_m, distance_m, azimuth_deg, skipped_reason, frames, v0_hits, accepted_frames, score, accept, trunc_top, trunc_bottom, margin_1..6`）
   - `manifest_5class.yaml`（含各 `(layout, instance)` 的 3D `aabb: [[x_min, y_min, z_min], [x_max, y_max, z_max]]`）
   - `frame_evidence.jsonl`（含逐帧 `projection: [x1, y1, x2, y2]`、`top`、`bottom`）
2. **G3.9 C（c1–c3 校准集，0.36 m，chair/table）**：
   - 目录：`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261119_G3.9_层级划分与保形校准/C_calibration/`
   - `viewpoints.csv`（含 `view_id, layout, instance, asset, query_class, label, distance_m, candidate_frames, s, P0_margin_1..6, P0_verdict_1..6`）
   - `plans/c1.jsonl`、`c2.jsonl`、`c3.jsonl`（确认 `h = 0.36`）
   - 实例 3D `aabb` 优先按 `(layout, instance)` 从 `G4.0 A/manifest_5class.yaml` 关联；若个别实例未在 `manifest_5class.yaml` 中出现，按同 `asset` 的 `z_max - z_min`（叠加地面高度）回退，并在 `README.md` 标明回退条数。
3. **已有闭环日志（只读审计）**：
   - G3.6、G3.8（`20261118_G3.8_修正与第二次留出`）、G3.9 D（`20261119_G3.9_层级划分与保形校准/D_heldout3`）中的 `static` 臂日志/汇总文件。

---

## 4. 零参数几何不确定性定义

对每个视点（已知相机高度 $h_{\text{cam}}$、水平距离 $d$、目标 3D AABB 顶高 $z_{\max}$ 与底高 $z_{\min}$），计算以下几何量：

1. **物体顶部相对相机的仰角**：
   $$\phi_{\text{top}} = \arctan\!\left(\frac{z_{\max} - h_{\text{cam}}}{d}\right)$$
2. **解析上沿截断临界距离**（当 $d < d_{\text{trunc}}$ 时，物体顶部理论上必然超出图像上沿）：
   $$d_{\text{trunc}} = \frac{\max(0,\; z_{\max} - h_{\text{cam}})}{\tan(\alpha + \text{VFOV}/2)}$$
   并记录截断比 $r_{\text{trunc}} = d_{\text{trunc}} / d$（$r_{\text{trunc}} > 1$ 等价于 $d < d_{\text{trunc}}$）。
3. **相机低于顶面标志**（判断能否俯视水平顶面，如桌面/床面）：
   $$\Delta h_{\text{top}} = z_{\max} - h_{\text{cam}}, \qquad \text{below\_top} = \mathbb{I}(h_{\text{cam}} < z_{\max})$$
4. **图像平面上沿裕度**（仅 `G4.0 A` 从 `frame_evidence.jsonl` 提取）：
   - 取 6 帧投影框 `y1` 的中位数作为 `edge_top_px`，并保留 `trunc_top` 帧数。

基于上述几何量，按**两条预设零参数规则**分别划分 `geo_uncertain` vs. `geo_verifiable`（严禁按结果调参）：

- **规则 G1（纯视锥上沿截断）**：
  $$\text{geo\_uncertain}_{\text{G1}} \iff d < d_{\text{trunc}}$$
  （同时对照图像平面版本：`trunc_top >= 3` 帧。）
- **规则 G2（上沿截断 或 仰角过陡的掠射视角）**：
  $$\text{geo\_uncertain}_{\text{G2}}(\phi_0) \iff (d < d_{\text{trunc}}) \;\lor\; (\phi_{\text{top}} > \phi_0)$$
  固定在 $\phi_0 \in \{10^\circ,\; 15^\circ,\; 20^\circ\}$ 三个预设角度上分别报告完整指标（不做最优挑选，全部输出）。

---

## 5. 执行步骤与产出文件

输出目录：`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261125_M1_几何不确定性离线验证/`

请在该目录下放置分析脚本 `analyze_geometric_uncertainty.py`，并生成以下 **4 张 CSV 表**与 **1 份 `README.md`**：

### 表 1：`analytical_vs_measured_truncation.csv`
- 数据源：`G4.0 A` 中 `cohort == "height_grid"`（有效非跳过视点）。
- 按 `(query, role, height_m, distance_m)` 分组，输出：
  - `n_views`
  - `mean_z_max`、`mean_d_trunc`、`mean_phi_top_deg`
  - `pred_trunc_rate`（解析公式判 `d < d_trunc` 的比例）
  - `meas_trunc_top_rate`（实测 `trunc_top >= 3` 的比例）
  - `static_p0_accept_rate`（`accept == True` 的比例）
  - `v0_hit_rate`（`v0_hits > 0` 的比例）

### 表 2：`target_rejection_by_geo_zone.csv`
- 数据源：分别在 `G4.0 A`（按 `height_m` 分为 `0.36` 和 `0.88`，覆盖 5 类）和 `G3.9 C`（`0.36`，chair/table，按人工复核 `label` 区分 `target` / `confuser`）上计算。
- 对每种规则（`G1_analytical`、`G1_image_trunc`、`G2_10deg`、`G2_15deg`、`G2_20deg`），按 `(dataset, height_m, query, role_or_label, zone)` 分组（`zone ∈ {geo_verifiable, geo_uncertain}`，另给 `query == "ALL"` 汇总行），输出：
  - `n_views`
  - `accept_rate`（$S \ge -0.10$）
  - `perceptual_reject_rate`（有候选匹配且 $S < -0.10$；`G4.0 A` 为 `v0_hits > 0 and score < -0.10`，`G3.9 C` 为 `candidate_frames > 0 and s < -0.10`）
  - `no_evidence_rate`（无匹配，$S = -1$）
  - `strong_neg_rate`（$S < -0.35$ 且有候选匹配）
  - `total_miss_rate`（$1 - \text{accept\_rate}$）

### 表 3：`abstain_blacklisting_simulation.csv`
- 目的：在实例级多视角序列上，离线模拟“落入 `geo_uncertain` 时不计入感知拉黑计数（改为非感知冷却）”对**真目标误拉黑**与**易混物误接受**的影响。
- 数据源：`G4.0 A`（0.36 m，按 `(layout, query, role, instance)` 分组，每实例包含多个距离/方位视点）与 `G3.9 C`（按 `(layout, query_class, label, actual_instance)` 分组）。
- 协议（固定随机种子，无调参）：
  - 对每个至少有 2 个有效视点的实例，按两种视点访问顺序分别回放：
    1. `near_to_far`（先近后远，模拟机器人近距先遇截断再退远/换视角）；
    2. `random_100`（固定种子 `seed=42` 随机打乱 100 次取均值）。
  - 对比两种策略：
    - `baseline_static_p0`：任意视点出现感知拒绝即 `rej_count += 1`，`rej_count >= 2` 拉黑停止；任一视点 `ACCEPT` 即提交停止。
    - `geo_abstain`（分别测 `G1_analytical`、`G2_15deg`、`G2_20deg`）：仅当 `zone == geo_verifiable` 时感知拒绝才计入 `rej_count += 1`；若 `zone == geo_uncertain`，感知拒绝不拉黑、计入非感知冷却（累计 3 次非感知排除，与现有状态机一致）。
  - 输出按 `(dataset, order, rule, query, role_or_label)` 分组：
    - `n_instances`
    - `baseline_accept_rate`、`geo_abstain_accept_rate`、`delta_accept_rate`
    - `baseline_blacklist_rate`、`geo_abstain_blacklist_rate`
    - `mean_views_used_baseline`、`mean_views_used_geo_abstain`

### 表 4：`closed_loop_blacklist_audit.csv`
- 目的：核查已有闭环留出批次（G3.6、G3.8、G3.9 D）的 `static` 臂日志中，真目标被“感知拒绝拉黑”的真实发生频次。
- 输出每批次一行（含总计）：`batch, n_episodes, n_target_verify_events, n_target_perceptual_rejects, n_target_blacklisted, n_confuser_blacklisted, distance_logged (yes/no)`。
- 若某些批次日志未记录候选真假标签或距离字段，如实填 `unlogged` / `no` 并在 `README.md` 说明原因，**不要反推猜测或重跑仿真**。

### `README.md`
简要记录：
1. 实际读取的输入路径、有效行数、丢弃/缺失条数及 `aabb` 回退条数；
2. 4 张 CSV 的关键数字摘要（不自行做“是否进闭环”的最终拍板）；
3. 遇到的任何字段差异或异常。

---

## 6. 停点

完成上述脚本运行、生成 4 张 CSV 与 `README.md` 后**立即停止**，将结果摘要提交审核，等待下一步决策。
