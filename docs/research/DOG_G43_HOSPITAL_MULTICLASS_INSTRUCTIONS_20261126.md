# G4.3 医院跨场景多类闭环：执行指令（2026-11-26）

本文件交给执行 agent。目标：在 `aws_hospital` 上用冻结的 G4.2(r2) 方法，对 `chair` / `table`（必做）与 `sofa` / `bed`（视 Stage 0 结果）做小规模 `none` vs. `static` 配对闭环。执行前先读 `src/semantic_mapping/AGENTS.md`、`docs/RUNBOOK.md`、`docs/INDOOR_GAZEBO_BENCHMARK.md`。

## 0. 总规则

- **方法冻结**：不改 τ=0.5、θ=−0.10、6 帧第 4 次序统计量、1.0 m 冷却、3 次非感知失败排除、G4.2 行为树与 Nav2 参数（`config/nav2_sim_geometry_params.yaml`）、155 词 V2 词表。不为医院加词、不调阈值。允许改的只有第 2 节列出的 GT/评分/资产加载代码。
- **不提交**：不 `git commit` / `push`。不 reset、不清理既有脏文件。开工前记录 `git -C src/semantic_mapping status --short --branch` 与 HEAD 到批次 README。
- **批次目录**：`/home/yk/ws/indoor_benchmark_runs/aws_hospital/20261126_G4.3_医院跨场景多类闭环/`。已有 `stage0_smoke/` 是上一轮的无效冒烟，**保留不删**，新结果写入新子目录（`stage0_r1/`、`stage1_starts/`、`stage2_formal/`）。
- **隔离环境**：每次运行用独立 `ROS_DOMAIN_ID`（1–232）和 `GAZEBO_MASTER_URI=http://127.0.0.1:<空闲端口>`。启动前确认没有残留 `gzserver` 或 ROS 进程。
- **运行入口**：`ros2 run` 入口在本机 PATH 里不可用，统一用 `python3 -m semantic_mapping.gazebo.indoor_batch ...`。bash 里不要在 `source /opt/ros/humble/setup.bash` 之前开 `set -u`，否则会报 `AMENT_TRACE_SETUP_FILES: unbound variable`。
- **pytest**：`python3 -m pytest -p no:anyio ...`（本机 anyio 插件与 pytest 版本冲突）。
- **构建**：`cd /home/yk/ws && colcon build --base-paths src --packages-select semantic_mapping --symlink-install`（必须带 `--base-paths src`，否则会扫到 `lite3_offline_runs` 里的 venv）。

## 1. 已完成的工作（只核对，不重做）

上一轮已在主工作树做了以下**未提交**改动，并通过 62 项相关单测：

| 文件 | 改动 |
| --- | --- |
| `semantic_mapping/offline/static_geometry.py` | 新增 `load_obj_triangles`、`_resolve_model_dir`（同时查 `models/` 与 `fuel_models/`）、`_resolve_mesh_path`（`model://`、`file://`、大小写 `.DAE`）；`_visual_triangles` 支持 `.obj` |
| `semantic_mapping/gazebo/task_acceptance.py` | `_model_world_pose`：读取 `<include><pose>`，与 `<model><pose>` 组合；`load_world_geometry` 跳过 `z < −1` 的虚空模型 |
| `semantic_mapping/gazebo/indoor_benchmark.py` | `_load_case` 的 GT 位姿校验在缺 `<model><pose>` 时回退到 `<include><pose>` |
| `launch/semantic_sim.launch.py` | `world:=<绝对路径>` 时把 `<world>/../models` 和 `../fuel_models` 加入 `GAZEBO_MODEL_PATH`（batch 运行器传的是绝对路径，没有这一项医院模型会全部丢失） |
| `semantic_mapping/runtime/ovn/verification.py` | `CLASSES` 增补 `'sofa'`、`'sofa, couch, lounge'` → `sofa`；`'bed'`、`'bed '` → `bed`（与 G4.0 A P0 口径一致）。`chair` 与 `table` 映射不变；`instance_map.py:26` 按类别分实例，不跨类合并 |
| `test/test_static_geometry.py`、`test/test_task_acceptance.py` | 新增 OBJ 三角化、`fuel_models` 解析、`include/pose` 与虚空模型跳过三项测试 |

上一轮冒烟（`stage0_smoke/`）的事实，作为本轮输入：

1. **`chair` 与 `table` 冒烟（起点 `(0.0, −3.5)`）两次尝试都在 ready 之前退出**。接触日志显示从 0.197 s 起 Go2 的躯干和后腿持续接触 `aws_robomaker_hospital_floor_01_walls_1`，`sim_sensor_gate` 因 `imu_not_stable` 退出，Nav2 bringup 中止。判断：起点落在墙体碰撞体内或紧贴墙体。
2. **`sofa` 冒烟（起点 `(−8.5, −26.5)`）跑满 180 sim s，没有发布**。7 次验证得到 3 次 REJECT 和 4 次 NO_EVIDENCE。候选 AABB 很小（约 0.37×0.10×0.16 m），投影框约 20×18 px，与之重叠的 V2 标签主要是 `step, stair` 和 `floor`；最好的同组证据是 `armchair`，IoU 0.27。另有 2864 条与 `CoffeeTable_01_1`（高 0.32 m）的禁止接触。
3. **`bed` 冒烟（起点 `(7.0, −7.5)`）跑满 180 sim s，没有发布**。候选位于 `MalePatientBed_1` 附近，V2 出现 `bed`，score 0.35，但 IoU 0.21 低于 0.5，因此判 REJECT；冷却后的复核为 NO_EVIDENCE。接触覆盖连续，禁止接触为 0。
4. 4 个回合的 `Turning 1.57` 都是 0，不需要额外处理。
5. **已确认的 GT 几何缺陷（必须先修，见 2.1）**：`load_dae_triangles` 对医院 DAE 的朝向算错了。医院地板 visual 加载后范围为 x∈[−12.5, 12.5]、**y∈[−0.18, 0]、z∈[−35, 21]**，正确应为 y∈[−35, 21]、z≈0；墙体也是同样的错误。原因是医院 DAE 声明了 `Y_UP`，节点上的 `rotateY 90 / rotateZ −270` 已经把网格转成 Z 向上，代码又额外叠加了一次 Y→Z 旋转。Small House 资产（例如 `aws_ChairA_01_visual.DAE`）声明的是 `Z_UP`，不受影响。**因此上一轮基于医院几何算出的起点净空、LOS 和 `occluder` 结果全部作废**，`sofa` 与 `bed` 的验收结果也要在修复后重新评分。

## 2. Stage 0：修复与准入冒烟

### 2.1 修复 DAE 朝向

- 修改 `static_geometry.load_dae_triangles`，使医院 DAE 的结果与 Gazebo 实际摆放一致。由于 Gazebo 中医院地板是水平的（机器人能站立），以“只应用节点变换和单位、不额外叠加 up_axis 旋转”为首选方案。最终规则以下面两条核对为准。
- 必须同时满足两条：
  1. （2026-11-26 修订）医院 GT 与 Gazebo 11 原生 MeshManager 加载结果逐模型一致：地板、墙体以及清单中全部 33 个目标实例和至少 10 个易混物（推车、手术车、储物架、轮椅、柜子），世界系 AABB 各分量偏差 ≤ 1e-3 m。另需地板顶面 z_max∈[−0.01, 0.01]，XY 范围约为 [−12.5, 12.5] × [−35, 21]。地板厚 0.175 m，墙体埋入地下的部分是资产本身的特性，可以接受。
  2. **Small House 零变化**：改动前后，对 `config/benchmark/small_house_g3_chair_20261114.yaml`、`small_house_g3_table_20261114.yaml` 以及 G4.2 3b 的 `v4/v5/v6_{chair,table}.yaml` 中全部 targets 调用 `load_target_references`，三角形数组逐元素相等（`np.array_equal`）。先保存改动前的结果再修改。
- 新增一条单测：用最小 DAE（`Y_UP`，节点上带 `rotateY 90` 与 `rotateZ 90`）断言输出为 Z 向上。

### 2.2 回归测试

```bash
cd /home/yk/ws && source /opt/ros/humble/setup.bash && colcon build --base-paths src --packages-select semantic_mapping --symlink-install && source install/setup.bash
python3 -m pytest -p no:anyio -q src/semantic_mapping/test --ignore=src/semantic_mapping/test/test_flake8.py --ignore=src/semantic_mapping/test/test_pep257.py
```

报告通过数和失败数。G4.2 收口时为 152 passed，本轮应在此基础上增加新测试。

### 2.3 重新选起点

用修复后的几何（`load_world_geometry` 加载医院全部模型，排除 floor、ceiling、Carpet、ramp，只保留 z∈[0.08, 1.5] 的三角形；点到三角形的距离包含三角形内部）为每个类别挑选候选起点：

| 类别 | 区域 | 起点数 |
| --- | --- | --- |
| `chair` | 中厅办公区（`Chair_1..4`、`OfficeChairBlack_1..2`）1 个；北侧候诊区（`PotatoChipChair_*`）1 个 | 2 |
| `table` | 中厅（`AdjTable_1..2`）1 个；西侧病房（`BedTable_1` 或 `BedsideTable_1`）1 个 | 2 |
| `sofa` | 西南休息室外侧走廊或门口 | 1 |
| `bed` | `MalePatientBed_1` 所在病房外走廊 | 1 |

每个起点须满足：与任何障碍物足迹的距离 ≥ 0.8 m；到最近同类 GT 可见表面 3–7 m；位于连通的走廊或房间内，不在封闭区或墙体内。每类多准备 1 个备选。

每个候选起点先跑一个 `expected: start_validation` 案例（不发查询）。只有在 ready、静止，且没有任何白名单外接触的情况下才能采用。用 Gazebo 接触日志实际出现的地面模型名核对接触白名单，并记录实际出现过的名字。当前白名单：`ground`、`ground_plane`、`aws_robomaker_hospital_floor_01_floor_1`、`aws_robomaker_hospital_ramp_01_1`、`aws_robomaker_residential_Carpet_01_1`。

### 2.4 准入冒烟（每类 1 回合，`static`，seed 7，`query_timeout_sim_sec: 300`）

- 从每类通过验证的第一个起点各跑 1 回合，共 4 回合，结果写入 `stage0_r1/`。
- 修复几何后，用 `score_navigation_task` 对上一轮 `stage0_smoke/` 中 `sofa` 与 `bed` 的 run 重新评分，输出写入 `stage0_r1/rescore/`。不要覆盖原文件。
- 为每个回合导出：

  | 字段 | 内容 |
  | --- | --- |
  | 失败阶段 | `functional_stage` |
  | 发布记录 | 发布数，以及每次发布对应的最近 GT 模型（在全部 178 个模型中找，记录名称和表面距离） |
  | 验证记录 | 每次验证的 verdict、margin，以及同组和异组最高 V2 标签及其 IoU |
  | 机制计数 | `spin_aborted` 次数、`Turning 1.57` 次数 |
  | 接触 | 接触覆盖情况和禁止接触的模型 |
  | 时间 | 仿真秒与墙钟秒 |
  | 截图 | 每次 verify 选 1 张 RGB（来自 `record_dir/rgb`），存到 `stage0_r1/<case>/verify_frames/` |

**Stage 0 完成后停止**，提交 2.5 节所列内容等待审核。没有放行不得开始 Stage 2。

### 2.5 Stage 0 提交物

- 写批次 README，内容包括 git 状态、修改文件清单，以及 `git diff -- <上述文件>` 导出到 `code.diff`。
- 2.1 两条核对的实际数值。
- 2.2 的测试结果。
- 2.3 的候选起点表：坐标、朝向、净空、到最近同类目标的距离，以及 `start_validation` 的结果。
- 2.4 的逐回合表和重评分表。
- 运行过程中遇到的异常与处理。

## 3. Stage 1：冻结清单与合同（Stage 0 放行后）

- 正式清单写入 `src/semantic_mapping/config/benchmark/hospital_g43_multiclass_20261126.yaml`。顶层字段对齐 Small House G3 清单：`world_package: aws_robomaker_hospital_world`、`world_file: hospital.world`、`gt_frame: world`、`gt_reference: sdf_top_level_model_origin`、`target_origin_tolerance_xy_m: 1.5`、`stop_observation_sim_sec: 5.0`、`negative_observation_wall_sec: 15.0`、`query_backend: ovn`。
- 目标 GT：
  - `chair`：22 个（`Chair_1..4`、`OfficeChairBlack_1..2`、`PotatoChipChair_1..16`）
  - `table`：6 个（`AdjTable_1..2`、`BedTable_1..2`、`BedsideTable_1`、`aws_robomaker_residential_CoffeeTable_01_1`）
  - `sofa`：3 个（`Sofa_01_1`、`SofaB_01_1..2`）
  - `bed`：2 个（`TrolleyBedPatient_1`、`MalePatientBed_1`）
  - `PatientWheelChair_1` 不计入 `chair`，作为易混物。3 个虚空模型不进清单。
- 每类一份合同，写入 `config/benchmark/hospital_navigation_acceptance_<class>_20261126.json`。内容以 `small_house_navigation_acceptance_v3_20261110.json` 为底，只改 `version`、`target_class` 和 `allowed_contact_models`（用 2.3 实测确认的名字）。
- 只纳入审核放行的类别和起点。清单与合同冻结后不得再改。

## 4. Stage 2：缩减版正式配对闭环（Stage 1 冻结后）

### 4.1 矩阵（最多 24 回合）

| 类别 | 起点 | 种子 | 臂 | 回合数 |
| --- | --- | --- | --- | ---: |
| `chair` | 2 | 7、17 | `none`、`static` | 8 |
| `table` | 2 | 7、17 | `none`、`static` | 8 |
| `sofa`（放行才跑） | 1 | 7、17 | `none`、`static` | 4 |
| `bed`（放行才跑） | 1 | 7、17 | `none`、`static` | 4 |

### 4.2 案例公共字段

除 `arm` 和 `verify_policy` 外，同一（类别，起点，种子）的两臂完全相同：

```yaml
expected: navigation_success
instance_policy: nearest_same_class_gt
mapping_pitch_rad: 0.3
mapping_pitch_hold_sim_sec: 10.0
warmup_sim_sec: 15.0
gt_scoring_only: true
startup_timeout_wall_sec: 320.0
query_timeout_sim_sec: 300
query_timeout_wall_sec: 1500
evidence_mode: bounded_views
explore_enabled: true
verification_partition: P0
# none 臂：arm: none,   verify_policy: none
# static 臂：arm: static, verify_policy: static
```

### 4.3 执行

- 排程先写成 `stage2_formal/config/schedule.csv` 并冻结。顺序按（类别，起点，种子）分组，组内先 `none` 后 `static`。
- 每回合的调用：

```bash
python3 -m semantic_mapping.gazebo.indoor_batch \
  --manifest src/semantic_mapping/config/benchmark/hospital_g43_multiclass_20261126.yaml \
  --case <case_id> --output <stage2_formal>/runs/<case_id> \
  --nav-params-file src/semantic_mapping/config/nav2_sim_geometry_params.yaml \
  --contract src/semantic_mapping/config/benchmark/hospital_navigation_acceptance_<class>_20261126.json \
  --contact-plugin /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261108_几何导航底座接触监测与暖机/config/contact_audit_v5/build/libgo2_contact_audit.so \
  --allowed-contact-model <每个白名单名各一次> \
  --timeout-wall-sec 2200
```

- **基础设施失败**沿用 G4.2 规则：在查询发出之前失败（例如 `simulation_exited_before_ready`）时，最多重试至同一 attempt 上限；查询发出之后的一切结果都计入该回合。所有尝试都保留在 `attempts.jsonl`。
- 支持断点续跑：已有 `result.json` 的回合跳过。用 `progress.json` 记录进度。

### 4.4 评分与汇总

复用 G4.2 的逐回合评分口径（`stage2b_targeted_verify/run_targeted.py` 中的 `runner` 及 `stage3b_r2_formal/summarize_heldout.py`），只改路径，不改字段定义。

- 输出 `stage2_formal/episode_scores.csv`，每回合一行，字段：
  - 标识：case_id、类别、起点、种子、臂
  - 结果：闭环成功、正确发布、错发布、无发布、`functional_stage`
  - 安全：禁止接触及接触模型
  - 机制：`spin_aborted`、`Turning 1.57`
  - 耗时：验证累计时间（仿真秒）、首次发布时间、总仿真秒
  - 发布详情：每次发布最近的 GT 模型名（在全部模型中找）及表面距离
- 输出 `stage2_formal/summary.csv`，按“类别 × 臂”汇总，另加全体合计。再给出配对表：同一（类别，起点，种子）下两臂成功与否的四格计数，以及 McNemar 精确检验的 p 值，只作描述性报告。
- 输出 `wrong_publications.csv`，逐条列出错发布：被误发布的医院模型及其类型（推车、手术车、储物架、轮椅、柜子等），并附一张验证截图。

### 4.5 文档收口

- 写批次 README，按 AGENTS.md 要求说明目的、实际配置、过程和结果，列出所有尝试与排除项。
- 在 `docs/INDOOR_GAZEBO_BENCHMARK.md` 的“医院场景”一节补充清单与合同路径。
- 不改论文目录。论文收编由审核方决定。
- 最后运行 `git -C src/semantic_mapping diff --check`。

## 5. 汇报格式

每个 Stage 结束时，汇报以下内容：

1. 做了什么、实际参数。
2. 结果表，或结果表的路径。
3. 与指令不一致的地方及原因。
4. 未完成或未验证的项。

不要自行判断“通过”与否。

## 6. Stage 0b：chair/table 发现链路诊断（2026-11-26 审核后追加）

Stage 0 审核结论：

- **`bed` 不进入正式矩阵。** V0 的 `bed` 候选框与 `floor, flooring` 框的 IoU 约为 0.98，`bed` 得分 0.35–0.37，`floor` 得分 0.57–0.75，全部帧的 margin 都在 −0.26 到 −0.75 之间。论文中作为域偏移观察记录，不进入主表。
- **`sofa` 有条件保留。** 请求 10:4 中有 3 帧满足同组 IoU ≥ 0.5 且 margin ≥ −0.10，视点分数 s = −0.109，接近阈值。
- **`chair` 与 `table` 暂缓。** 两个回合的验证请求都是 0。V0 在 chair 回合检出 `chair` 302 次（最高 0.88），但整个回合的实例总数只有 1–2 个（所有类别合计）；table 回合最多 9 个。问题在 V0 → 三维实例 → 可发布这一段，而不在复核器。原因查清之前，`none` vs. `static` 的对比没有意义。Stage 1 与 Stage 2 继续冻结。

### 6.1 诊断回合（最多 2 回合，不计分，不改任何方法代码或参数）

- 起点 `chair_office_r1` 和 `table_middle_r1`，配置与 Stage 0 准入冒烟完全相同（`static`、seed 7）。
- 在发送查询之前，于同一 ROS 域启动被动录包：

  ```bash
  ros2 bag record -o <stage0b>/<case>/bag <主题列表>
  ```

  主题列表：`/clock`、`/tf`、`/tf_static`、detector 实际订阅的点云主题（以 `config/ovn_sim.yaml` 和 `detector.py` 为准）、`/ovn/observations`、`/ovn/instances`、detector 的统计主题（以 `detector.py` 中 `self.stats` 的 publisher 名为准）、task_manager 的状态主题。**不要录 RGB**，`record_dir` 中已保存 RGB 和 V0 结果。
- 录包会额外占用 CPU，所以这两个回合只用于诊断，结果不进入任何统计。

### 6.2 离线漏斗分析（复用 `detector.py` 中未修改的 `lift` / `object_cluster`，以及 `semantic_projection.py` 的投影函数，参数与 `ovn_sim.yaml` 一致）

对 `frames.jsonl` 中每个 V0 的 `chair` / `table` 组检测（`table` 组包括 `table`、`coffee table`、`dining table`、`desk`），先取时间戳最近的点云（间隔 ≤ 0.1 s）和同时刻的 TF，再按与 detector 相同的流程判定，并归入下列一档：

| 档 | 含义 |
| --- | --- |
| D0 | 没有同步点云或 TF |
| D1 | 框内（内缩 10%）点数 < 10 |
| D2 | 高于地面 0.05 m 的点数 < 10 |
| D3 | 聚类后点数 < 10 |
| D4 | 成功生成观测 |

同时标注每次检测的 GT 归属：用 `result.json` 中的 world/odom 对齐，判断框中心命中哪个 GT 模型投影后的 visual AABB，记录模型名（不属于任何 GT 时记为“无”）和机器人到该模型的距离。

再对 33 个目标实例分别统计：机器人在 2 m、4 m、6 m 范围内时，每帧点云落入该实例 GT AABB（外扩 0.05 m）的点数，给出中位数和最大值。

### 6.3 实例与探索

- **实例演化**：从 `/ovn/instances` 导出每个实例的类别、`n_views`、`evidence`、`publishable` 随时间的变化；从 `/ovn/observations` 按类别统计观测数。
- **轨迹图**：在医院平面图上叠加机器人轨迹（由 TF 换算到 world 系），标出 GT 目标和所有探索目标点。另附一张表，列出每个 `explore_goal_blocked`、`explore_goal_failed`、`spin_failed` 事件的时间、位置和原因。

### 6.4 提交物

写 `stage0b/README.md`，包含：

- 按类别统计的漏斗表（D0–D4 计数）；
- D4 中命中 GT 与未命中的比例；
- 检测距离分布；
- 每个目标的 LiDAR 点数表；
- 实例演化表；
- 轨迹图和探索失败事件表。

可以列出你认为的原因假设，但不要修改代码，也不要自行开展修复实验。完成后停止，等待审核。

## 7. Stage 0c：医院家具碰撞体与 LiDAR 可见性核查（2026-11-26 审核 Stage 0b 后追加）

审核结论：Stage 0b 显示，距离 ≤ 2–6 m 时，`Chair_1..4`、`AdjTable_1/2`、`OfficeChairBlack_1/2` 落入 GT AABB 的 LiDAR 点数中位数都是 0；`AdjTable_1` 在 ≤ 2 m 的 65 帧中全部为 0 点。与此同时，`MalePatientBed_1` 在 ≤ 2 m 时中位数达到 887 点。这说明仿真 LiDAR 基本看不到部分医院家具。如果这种情况属实，原因在仿真资产或传感器，而不在方法本身。另外，Gazebo 的接触审计同样依赖碰撞体：碰撞体有问题时，“0 禁止接触”也不能作为可信证据。在弄清原因之前，Stage 1 与 Stage 2 继续冻结，方法代码与参数也继续冻结。

本阶段**以离线分析为主**。仿真最多只跑 1 次，即 7.3 的静态探测。

### 7.1 碰撞体与可视体对照（离线，沿用 Stage 0 的 Gazebo 11 MeshManager 做法）

覆盖范围：33 个目标实例，Stage 0 核对过的 13 个易混物，以及作为对照的 `MalePatientBed_1`、`CoffeeTable_01_1`、`SofaB_01_2`。对每个模型，按 SDF 中 collision 的 `<uri>`、`<scale>`、`<pose>` 以及 link/model 位姿，计算碰撞体的世界系 AABB，并与 visual 的世界系 AABB 对照。

每个模型输出以下字段：

| 字段 | 说明 |
| --- | --- |
| 格式 | collision 网格的文件格式 |
| 加载结果 | collision 网格是否成功加载，以及三角形数 |
| AABB | collision 与 visual 的 AABB |
| IoU | 两个 AABB 的三维 IoU |
| 偏差 | 两个 AABB 的中心偏移与各轴尺寸比 |
| 同文件 | collision 与 visual 是否为同一个文件 |

### 7.2 已有日志与录包复查（离线）

1. 在 Stage 0、Stage 0b 全部 `simulation.log` 与 `gzserver` 日志中检索 mesh、collision、`Unable`、`unsupported`、`Error`、`Warning` 等与网格加载相关的信息。按模型汇总，并附原文行号。
2. 读取 Go2 URDF/xacro 中 LiDAR 传感器的定义，记录以下内容：
   - 传感器的 `type`（`ray` 或 `gpu_ray`）；
   - 所用插件；
   - 水平与垂直视场角；
   - 采样数；
   - 安装高度。

   据此判断该 LiDAR 采样的是碰撞体还是可视体。
3. 用 Stage 0b 的两份录包，按 7.1 得到的**碰撞体 AABB**（外扩 0.05 m），重新统计每个目标在 ≤ 2 m、≤ 4 m、≤ 6 m 时的点数（帧数、中位数、最大值）。表格格式与 Stage 0b 相同，并与原来按 visual AABB 统计的结果并列。

### 7.3 静态 LiDAR 探测（仅在 7.1–7.2 无法解释“0 点”时运行，最多 1 次）

- 新写一个只含 `start_validation` 案例的清单，放在 `stage0c/config/`。起点设在 `AdjTable_1` 与 `Chair_2` 之间、两者都在 1.5–2.5 m 内的空地，朝向两者。运行前用修复后的几何核对净空 ≥ 0.6 m。
- 运行 `start_validation`，期间录制 `/livox/lidar`、`/tf`、`/tf_static`、`/clock`，录制时长不少于 20 sim s。
- 按 visual AABB 和 collision AABB 分别统计两个目标上的点数。另导出 1 张俯视散点图（点云叠加两种 AABB）。

### 7.4 Stage 0b 中两次 ACCEPT 后出现 `no_approach_goal` 的事件复查（离线）

针对请求 `1:1` 和 `2:2` 逐条给出：

- **实例情况**：实例的世界系质心与 AABB；在全部 178 个模型中离它最近的 GT 模型及其表面距离。
- **复核帧**：6 帧中每帧 V0 和 V2 的同组最高框（标签、得分、IoU），附 1 张截图。
- **未生成接近点的原因**：来自 `approach/` 记录，包括候选点数，以及可达、代价、视线等各项过滤分别剔除了多少。

如果被接受的“chair”实际对应病床或其他非椅子模型，需明确标出。

### 7.5 提交物

写 `stage0c/README.md`，包含：

- 7.1 的对照表；
- 7.2 的日志检索结果和 LiDAR 传感器定义摘要；
- 按 collision AABB 与 visual AABB 并列的点数表；
- 7.3 的结果，或说明“未运行”及理由；
- 7.4 的逐事件表。

只陈述事实与原因假设，不修改世界文件、资产或代码。完成后停止，等待审核。

## 8. Stage 0d：无遮挡起点补选与 `chair`/`table` 准入复测（2026-11-27 审核 Stage 0c 后追加）

审核结论：Stage 0c 证实 33 个目标的碰撞体与可视体对齐良好（`Chair_1..4` IoU=1.000、`AdjTable_1/2` IoU=0.988、`OfficeChairBlack_1/2` IoU=0.948、`PotatoChipChair_1..16` IoU=0.981），46 份日志无网格加载报错；静态探针在东侧中厅办公室内部 `(1.10, −3.15)` 处稳定采到 `AdjTable_1`（中位 590 点，0 零点帧）与 `Chair_2`（中位 185 点，0 零点帧）。因此医院资产、碰撞体与 LiDAR 链路均正常，不需要修改世界文件或资产。Stage 0/0b 的主要问题在于既有 `chair_office_r1` / `table_middle_r1` 起点按欧氏距离选在办公室外走廊，被隔墙挡住视线，且机器人探索在走廊反复受阻；两次 `chair` `ACCEPT → no_approach_goal` 均发生在远距离跨厅观测，目标周边 72/72 接近候选落在未建图区域（`UNKNOWN=255`），并非病床误接受。

在冻结 Stage 1 清单与启动 Stage 2 正式矩阵前，先完成一轮小规模无遮挡起点补选与 `chair`/`table` 准入复测（结果写入 `stage0d/`，保留既有 `stage0_smoke/`、`stage0_r1/`、`stage0b/`、`stage0c/` 只读不改）。**方法代码、阈值、Nav2 参数与 240 sim s 探索预算继续全部冻结**；`bed` 维持排除；`sofa` 沿用已通过的 `sofa_lounge_r2`，本阶段不重跑 `sofa`。

### 8.1 无遮挡起点补选（离线筛选 + 无查询验证）

1. **`chair` 起点**：
   - 起点 1 直接沿用 Stage 0 已通过 `start_validation` 的 `chair_waiting_r1`（`(-0.10, 11.90, z=0.35, yaw=-2.451)`，位于北侧开放候诊厅，净空 4.09 m），**无需重复验证**。
   - 补选起点 2（以及 1 个备选）：优先在**北侧候诊厅另一侧**（面向 `PotatoChipChair_9..16`，避免初始视野正对护士站组合模型 `aws_robomaker_hospital_nursesstation_01_1`）或**中厅办公区房间内部**（面向 `Chair_1..4` / `OfficeChairBlack_1..2`）。
2. **`table` 起点**：
   - 补选起点 1（东侧中厅办公区房间内部，面向 `AdjTable_1`）、起点 2（西侧中厅办公区房间内部，面向 `AdjTable_2`），另备 1 个备选（例如西侧病房内面向 `BedTable_1` 或 `BedsideTable_1`，若房间内无满足净空的点则说明并仅留 2 个主起点）。
3. **补选几何条件**（复用修复后的 178 模型几何）：
   - 与任何障碍物足迹距离 ≥ 0.8 m；
   - 位于主连通可行走区域内（与 Stage 0 一致）；
   - 到至少 1 个同类 GT 目标表面的距离在 **2.5–6.0 m** 之间（室内办公室放宽下界至 2.5 m，避免贴墙）；
   - **无墙体/障碍物遮挡**：从起点高度（z ≈ 0.30 m 与 z ≈ 0.45 m）向该同类 GT 目标可见表面抽样射线，确认存在无遮挡视线（并在表中记录无遮挡比例），初始 `yaw` 朝向该目标。
4. 对新增候选起点各跑 1 次 `expected: start_validation`（不发查询，seed 7，沿用 Stage 0 白名单与接触审计）。记录坐标、朝向、净空、最近同类 GT 及表面距离、视线无遮挡比例、以及 `start_validation` 完整结果。

### 8.2 `chair` 与 `table` 准入复测（共 2 回合，`static`，seed 7）

- 各跑 1 回合，结果写入 `stage0d/admission_smoke/`：
  1. `chair`：使用 `chair_waiting_r1`；
  2. `table`：使用 8.1 通过验证的东侧中厅办公区起点（面向 `AdjTable_1`）。
- 配置与 Stage 0 准入冒烟完全一致：`arm=static`、`verify_policy=static`、seed 7、P0、`mapping_pitch_rad=0.3`、`mapping_pitch_hold_sim_sec=10.0`、`warmup_sim_sec=15.0`、`query_timeout_sim_sec=300`（方法内部 240 sim s 冻结）、`query_timeout_wall_sec=1500`、`startup_timeout_wall_sec=320`。
- 不传正式验收合同，不改任何方法参数；保留原 `record_dir/rgb`、v5 原始接触日志与 `approach/` 记录。
- 每回合按 2.4 节相同字段导出汇总表：
  - `functional_stage` 与终态；
  - 发布数、每次发布的坐标与全部 178 个模型中最近 GT 模型及表面距离；
  - 每次验证的 `verdict`、`margin`、同组/异组最高 V2 标签及 IoU；
  - `no_approach_goal` 次数（若出现，附候选点淘汰分解）与 `explore_goal_blocked` / `spin_failed` / `spin_aborted` / `Turning 1.57` 次数；
  - 接触覆盖情况与禁止接触原始记录；
  - 查询仿真秒、查询墙钟秒、全尝试墙钟秒；
  - 每次 verify 选 1 张 RGB 截图存到 `stage0d/admission_smoke/<case>/verify_frames/`。

### 8.3 提交物

写 `stage0d/README.md`，包含：

- 8.1 补选候选起点表（含视线无遮挡比例）与 `start_validation` 结果表，以及起点在医院平面图上的位置示意图；
- 8.2 两回合准入复测汇总表、发布与验证明细表、关键截图索引；
- 运行中遇到的异常与处理。

不修改方法代码、世界文件、资产或既有归档；Stage 1 与 Stage 2 继续冻结。完成后停止，等待审核。

## 9. 放行决定与 Stage 1 / Stage 2 正式执行指令（2026-11-27 审核 Stage 0d 后追加）

审核结论与放行范围：Stage 0d 证实无遮挡起点下 `chair`（`chair_waiting_r1`）可在 40.5 sim s 内一次完成 `ACCEPT → 接近 → 发布 PotatoChipChair_8`（表面距 0.036 m，0 禁止接触），新增 `chair_waiting_east_r2` 亦通过 `start_validation`。`table`（`table_office_east_r1`）在近距对 `AdjTable_1` 完成 2 次高置信度 `ACCEPT`（`s=0.748`、`0.464`，`desk` IoU 0.990/0.988），但因办公室宽约 2.35 m、桌宽 1.61 m，在冻结 Nav2 膨胀与径向接近点规则下前侧被 `inscribed` 剔除、后侧自由空间与机器人不连通，两次均 0 接近点；西侧病房备选启动超时。因此正式解冻 **Stage 1 与 Stage 2**，但只纳入 `chair` 与 `sofa`，不再运行 `table` 与 `bed`。

### 9.1 冻结矩阵（共 12 回合）

| 类别 | 起点 ID | 坐标 `(x, y, z)` | `yaw` (rad) | 种子 | 臂 | 回合数 |
| --- | --- | --- | ---: | --- | --- | ---: |
| `chair` | `chair_waiting_r1` | `(-0.10, 11.90, 0.35)` | `-2.451162419945064` | 7、17 | `none`、`static` | 4 |
| `chair` | `chair_waiting_east_r2` | `(1.35, 11.40, 0.35)` | `-0.7156`（取 `stage0d/start_validation.csv` 精确值） | 7、17 | `none`、`static` | 4 |
| `sofa` | `sofa_lounge_r2` | `(-4.60, -24.60, 0.35)` | `-2.4817570655311845` | 7、17 | `none`、`static` | 4 |
| **合计** | **3 起点** | — | — | **2 种子** | **2 臂** | **12** |

- `table` 与 `bed` 不进入 Stage 1 正式清单与 Stage 2 矩阵，其 Stage 0 / 0b / 0c / 0d 证据归档保留。

### 9.2 Stage 1 冻结要求（按第 3 节）

1. 生成并冻结正式清单 `src/semantic_mapping/config/benchmark/hospital_g43_multiclass_20261126.yaml`：
   - 顶层字段与第 3 节完全一致；
   - GT 目标按第 3 节包含 `chair`（22 个）与 `sofa`（3 个）；`PatientWheelChair_1` 不计入 `chair`；3 个虚空模型不入清单；
   - 仅包含 9.1 节的 12 个正式案例，公共字段与第 4.2 节完全一致，起点坐标与 `yaw` 取 `stage0_r1/start_validation.csv` 与 `stage0d/start_validation.csv` 精确原值。
2. 生成并冻结两份合同：
   - `src/semantic_mapping/config/benchmark/hospital_navigation_acceptance_chair_20261126.json`
   - `src/semantic_mapping/config/benchmark/hospital_navigation_acceptance_sofa_20261126.json`
   - 以 `small_house_navigation_acceptance_v3_20261110.json` 为底，仅改 `version`、`target_class` 与 `allowed_contact_models`（沿用 Stage 0 实测确认白名单：`ground`、`ground_plane`、`aws_robomaker_hospital_floor_01_floor_1`、`aws_robomaker_hospital_ramp_01_1`、`aws_robomaker_residential_Carpet_01_1`）。
3. 核对清单可解析、合同字段完整后，**直接进入 Stage 2**，无需在 Stage 1 后二次停顿。

### 9.3 Stage 2 执行与交付要求（按第 4.2–4.5 节）

1. 排程写入 `stage2_formal/config/schedule.csv` 并冻结：按 `(category, start, seed)` 分组，组内先 `none` 后 `static`，共 12 回合。
2. 逐回合按第 4.3 节命令执行，写入 `stage2_formal/runs/<case_id>`；沿用独立 `ROS_DOMAIN_ID`、空闲 `GAZEBO_MASTER_URI`、查询前基础设施重试规则与断点续跑 `progress.json`。
3. 严格复用第 4.4 节评分与汇总口径，输出：
   - `stage2_formal/episode_scores.csv`
   - `stage2_formal/summary.csv`（含类别 × 臂汇总、全体合计、配对四格表与 McNemar 精确检验描述性 p 值）
   - `stage2_formal/wrong_publications.csv`（若任何回合发布到未建档模型如 `aws_robomaker_hospital_nursesstation_01_1` 旁办公椅，须如实按最近 GT 模型、表面距离与截图列报，不作手工豁免）
4. 按第 4.5 节完成文档收口：
   - 写 `stage2_formal/README.md` 并更新批次根目录 `README.md`（汇总 Stage 0–Stage 2 索引与 12 回合结果，保留全部既有子目录只读不删）；
   - 在 `src/semantic_mapping/docs/INDOOR_GAZEBO_BENCHMARK.md` 的医院场景一节补充冻结清单与两份合同路径；
   - 运行 `git -C src/semantic_mapping diff --check`；
   - 不改方法源码、参数、世界/资产，不改论文目录，不 `git commit` / `push`。完成后按第 5 节格式汇报并等待最终审核。
