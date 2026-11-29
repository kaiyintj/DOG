# 交接指令（M3）：路线 A（几何不确定性门控）闭环接入与对照评估

日期：2026-11-25\
目标仓库：`/home/yk/ws/src/semantic_mapping`\
产出目录：`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261125_M3_路线A闭环评估/`

---

## 1. 背景与任务目标

基于两轮离线验证结果：
- **M1（几何不确定性离线验证）**：`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261125_M1_几何不确定性离线验证/README.md`
- **M2（路线 A vs. 路线 B 离线对比）**：`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261125_M2_贝叶斯耦合更新离线对比/README.md`

路线 A（基于 LiDAR 3D AABB 与相机几何的零参数 `G2_15deg` 门控：落入几何退化区时不计入感知拉黑，转为非感知冷却换视角）在离线多视角回放中综合表现最优，且对易混物误接受几乎零增量。

本任务将路线 A 作为独立策略臂 **`static_geo`** 接入 OVN 验证状态机，并在 Gazebo 闭环中与现有主线 **`static`**（P0，无几何门控）做同条件对照评估。

---

## 2. 严格约束

1. **先遵守仓库规范**：动手前阅读 `/home/yk/ws/src/semantic_mapping/AGENTS.md`，记录仓库分支、HEAD 与 `git status --short --branch`。
2. **保护工作树**：保留所有既有脏文件与未跟踪文件，禁止 broad cleanup / reset / overwrite；**不做任何 `git commit` 或 `git push`**。
3. **保持 `static` 基线零改动**：现有 `verify_policy == 'static'` 的行为不得发生任何变化；路线 A 仅在新增臂 `static_geo` 上生效。
4. **零参数拟合、无冗余脚手架**：几何门控严格使用下方给定的相机参数与预设角度（$15^\circ$），不增加额外防御性封装或可调超参体系。
5. **严格遵守停点**：完成**阶段 1（代码 + 单测 + 2 回合冒烟）**后**立即停止**提交审核，获批后再执行阶段 2（完整闭环矩阵）。

---

## 3. 路线 A（`static_geo`）算法与代码改动规格

### 3.1 零参数几何门控定义（`G2_15deg`）
相机参数（来自 `src/unitree-go2-ros2/robots/descriptions/go2_description/xacro/robot.xacro`）：
- $\text{HFOV} = 1.2217\text{ rad}$，图像分辨率 $640 \times 480$，安装俯仰角 $\alpha = 0^\circ$；
- $\text{VFOV} = 2\arctan\!\left(\frac{480}{640}\tan\!\left(\frac{1.2217}{2}\right)\right) \approx 0.9600\text{ rad}$，$\tan(\text{VFOV}/2) \approx 0.5206$。

在每次 `VERIFY_WAIT` 收到验证结果（`detail == 'frame_verdict'`）时，利用当前候选实例 3D AABB 与机器人位姿计算：
- 目标顶高：$z_{\max} = \text{float}(\text{context['aabb'][1][2]})$；
- 相机高度 $h_{\text{cam}}$：优先通过 `self.tf` 查询 `self.frame -> 'camera_color_optical_frame'` 的 `translation.z`；若 TF 暂不可用，回退为 `self.robot_height + 0.14`（若 `self.robot_height` 未初始化则回退 `0.36`）；
- 水平距离：$d = \text{math.dist}(\text{self.robot}[:2],\; \text{context['centroid']}[:2])$；
- 顶部仰角与解析截断距离：
  $$\phi_{\text{top}} = \text{degrees}\!\left(\text{atan2}(z_{\max} - h_{\text{cam}},\; d)\right), \qquad d_{\text{trunc}} = \frac{\max(0.0,\; z_{\max} - h_{\text{cam}})}{\tan(\text{VFOV}/2)}$$
- 几何退化区判定（`G2_15deg`）：
  $$\text{geo\_uncertain} \iff (d < d_{\text{trunc}}) \;\lor\; (\phi_{\text{top}} > 15.0^\circ)$$

### 3.2 状态机接入点
仅涉及以下受影响文件（修改前请核对当前代码行号）：
1. `semantic_mapping/runtime/ovn/verification.py`
   - 在 `VERIFY_POLICIES` 中加入 `'static_geo'`。
2. `semantic_mapping/runtime/ovn/task_manager.py`
   - 将原 `self.verify_policy == 'static'` 的移动/冷却/转向逻辑（`release_cooldowns`、`next_viewpoint`、`verify_move` 中的 `position_reached` 与 `turn_skipped`）扩展为 `self.verify_policy in ('static', 'static_geo')`，确保移动与冷却行为与 `static` 完全一致。
   - 在 `finish_verification(self, verdict, detail, frames=())` 中：
     - 当 `detail == 'frame_verdict'` 时，计算 `(geo_zone, geo_d, geo_d_trunc, geo_phi_top_deg, geo_h_cam)`（`geo_zone` 为 `'geo_uncertain'` 或 `'geo_verifiable'`）。
     - 若 `self.verify_policy == 'static_geo'` 且 `detail == 'frame_verdict'` 且 `verdict != 'ACCEPT'` 且 `geo_zone == 'geo_uncertain'`：
       - 将 `failure_class` 置为 `'non_perceptual'`，`detail` 记为 `'geo_uncertain_abstain'`；
       - `progress['cooldown_count'] += 1`，`context['cooldown_count'] = progress['cooldown_count']`；
       - 走现有 `non_perceptual` 分支（满 `NON_PERCEPTUAL_FAILURE_LIMIT = 3` 排除，否则进入 1 m 冷却，**不递增 `viewpoint_count`、不触发感知拉黑**）。
     - 若 `verdict == 'ACCEPT'`，正常提交进入 `approach()`（不受几何门控阻止）。
   - 在 `self.emit('verification_decision', ...)` 中附加记录字段：`geo_zone`、`geo_d`、`geo_d_trunc`、`geo_phi_top_deg`、`geo_h_cam`（`static` 臂也一并记录以便事后对照分析，但不改变 `static` 臂的决策分支）。
3. `semantic_mapping/runtime/ovn/detector.py`、`launch/semantic_sim.launch.py`、`launch/ovn_sim.launch.py`
   - 确认 `verify_policy` 的合法值集合与参数透传均支持 `'static_geo'`（`detector.py` 只要 `verify_policy != 'none'` 即加载验证器并使用默认 `P0` 划分，核对无需额外特判）。
4. 单元测试
   - 在现有 OVN 单测中新增针对 `static_geo` 的单测，覆盖：
     - `geo_uncertain` + `REJECT`/`NO_EVIDENCE` $\rightarrow$ `non_perceptual` 冷却，不递增 `viewpoint_count`；
     - `geo_uncertain` + `ACCEPT` $\rightarrow$ 正常提交；
     - `geo_verifiable` + `REJECT` $\rightarrow$ 正常计入感知拒绝，2 次后拉黑；
     - `static` 臂在 `geo_uncertain` + `REJECT` 下行为保持不变（仍计感知拒绝）。

---

## 4. 分阶段执行流程

### 阶段 1：代码实现 + 单测 + 2 回合冒烟（**停点 1**）
1. 记录 `git status --short --branch` 与 `HEAD`，完成上述代码修改并运行 `git diff --check`。
2. `colcon build --packages-select semantic_mapping`（按 `docs/RUNBOOK.md` 环境），运行受影响的 `pytest` 单测并保存输出。
3. 在 Gazebo 中运行 **2 回合冒烟**（例如 `v4` 世界的 1 个 `chair` + 1 个 `table` 起点，使用 `verify_policy:=static_geo`，独立归档至 `20261125_M3_路线A闭环评估/smoke/`）：
   - 核对启动正常、无异常崩溃；
   - 核对事件日志中 `verification_decision` 正确输出 `geo_zone`、`geo_d`、`geo_d_trunc`、`geo_phi_top_deg`、`geo_h_cam`；
   - 将代码差异保存至 `20261125_M3_路线A闭环评估/code.diff`，撰写 `smoke/README.md`。
4. **立即停止并汇报阶段 1 产出**（代码 diff、单测结果、2 回合冒烟摘要与日志路径），等待审核后再进入阶段 2。

---

### 阶段 2：留出闭环对照矩阵（**仅在阶段 1 获批后执行**）
为避免与历史留出批次（G3.6 种子 `7/17/27`、G3.8 种子 `37/47/57`、G3.9 D 种子 `67/77/87`）数据泄露，本批次使用**全新未见种子**：
- **世界**：`v4`、`v5`、`v6`（沿用 G3.8 / G3.9 D 场景与 4 个起点：`rule_start_1`、`rule_start_3`、`table_rule_start_1`、`table_rule_start_3`）；
- **种子**：`97`、`107`、`117`；
- **对比臂**：`static`（P0 基线） vs. `static_geo`（P0 + `G2_15deg` 门控）；
- **总规模**：3 世界 × 4 起点 × 3 种子 × 2 臂 = **72 回合**（每臂 36 回合）；
- **协议与评分**：完全沿用 `20261119_G3.9_层级划分与保形校准/D_heldout3/` 的脚本、尝试上限（基础设施失败最多重试 3 次，取首个非基建失败记分）、1.5 m visual 表面成功合同、错发布与易混家具归因、v5 接触记录。

阶段 2 产出（写入 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261125_M3_路线A闭环评估/`）：
- `README.md`（按世界 × 臂、类别 × 臂、起点 × 臂汇总：记分回合数、成功数、错发布数、易混家具错发布数、无发布数、基建失败数、禁止接触数、验证累计时长中位数；另增统计：`static_geo` 中 `geo_uncertain_abstain` 触发次数、真目标/易混物感知拉黑次数对照）；
- `scores/episode_scores.csv`、`scores/verifications.csv`；
- `config/schedule.csv`、`code.diff`、`scripts/`、`logs/`、`runs/`。

完成后**立即停止**，提交结果摘要供审核决策。
