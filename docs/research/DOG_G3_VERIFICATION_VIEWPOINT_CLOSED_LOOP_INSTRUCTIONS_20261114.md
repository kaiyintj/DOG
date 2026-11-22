# G3 执行指令：提交前验证视点闭环（2026-11-14）

在 G1 的 OVN 管线中，于"选定候选实例"和"发布 `/goal_pose`"之间加入验证步骤，然后在 Small House 开发集上，用四种验证策略跑闭环对比。
只做必要的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。下文"冻结"的数值在开发和正式运行中一律不得调整。

## 0. 代码准备

1. 当前 OVN 代码位于 `src/semantic_mapping` 的 `g1-ovn` 分支，其中 `semantic_mapping/runtime/ovn/` 及相关 launch、配置文件尚未纳入 Git 跟踪。先把 G1 正式运行时使用的这份代码原样提交到 `g1-ovn`，提交信息写 `G1 OVN prototype as run`。
2. 从这次提交新建分支 `g3-verify`，以下所有改动都在这个分支上完成。

## 1. 离线补充分析（只用 G2h 已有数据，不做新的采集或推理）

数据来自 `indoor_benchmark_runs/aws_small_house/20261114_G2h_相机高度距离扫描/` 中的 `gate.csv` 和 `visibility.csv`。只统计目标实例中 V0 命中的位姿，τ=0.5，判定规则为 margin ≥ −0.10 即接受（NONE 计为不接受）。

- 截断：按 `trunc_top/bottom/left/right` 中任一为真，把位姿分成"有截断"和"无截断"两组，分别按 h × d 统计接受数和总数。
- 竖直可见比例：把 `vertical_visible_ratio` 分为 [0, 0.5)、[0.5, 0.8)、[0.8, 1.0] 三档，分别统计接受数和总数。
- 输出 `offline_visibility/accept_by_truncation.csv`、`offline_visibility/accept_by_vertical_ratio.csv`，每个文件配一张图。

## 2. 实现

### 2.1 检测节点 `detector.py`

- **全量留存**：每处理一帧，就保存这帧 RGB（JPEG，质量 85，文件名用图像时间戳纳秒值），并把这帧的全部 V0 检测（框、分数、标签）追加写入 `frames.jsonl`。保存目录由新参数 `record_dir` 指定。
- **第二个模型**：再加载一个 YOLO-World v2 L 实例，类别设为 G2a `vocabularies.json` 中的 V2（155 词）。它只在验证模式下运行，平时的建图检测仍然只用 V0。
- **验证请求**：订阅 `/ovn/verify_request`（`std_msgs/String`，JSON 格式：`request_id, instance_id, category, centroid, aabb`）。收到请求后，从下一帧可配对的图像开始，连续处理 **6 帧**。每帧的处理步骤：
  1. 用该帧的相机位姿和内参，把实例 AABB 的 8 个角点投影到图像上，取外接框并裁剪到图像范围内，作为投影框。若角点全在相机后方，这一帧记为 `NO_PROJECTION`。
  2. 在这一帧的 V0 检测中，找出类别组等于 `category`、且与投影框 IoU ≥ 0.30 的检测，取分数最高的一个作为待验框。没有符合条件的检测时，这一帧记为 `NO_MATCH`。
  3. 对这一帧运行 V2，按 G2e `evaluate_gate.py` 的规则计算 margin：τ = **0.5**，margin = 与待验框 IoU ≥ τ 的 V2 检测中，同组标签的最高分减去其他标签的最高分，没有检测的一侧记 0 分；若没有任何 IoU ≥ τ 的 V2 检测，这一帧记为 `NONE`。margin ≥ **−0.10** 时，这一帧记为 `ACCEPT`，否则记为 `REJECT`。尽量直接复用 `evaluate_gate.py` 的函数，不要重写。
  4. 保存这一帧的验证记录：RGB 文件名、投影框、待验框、全部 V2 检测、margin 和逐帧判定。
- **视点判定**：6 帧中只要有 1 帧为 `ACCEPT`，这个视点就判为 `ACCEPT`。如果没有任何一帧 `ACCEPT`，但至少有 1 帧为 `REJECT`，判为 `REJECT`。其余情况判为 `NO_EVIDENCE`。
- **发布结果**：把视点判定和逐帧记录发布到 `/ovn/verify_result`（`std_msgs/String`，JSON 格式），并追加写入 `record_dir/verify.jsonl`。

### 2.2 任务管理器 `task_manager.py`

- 新参数 `verify_policy`，可选值为 `none`、`static`、`near`、`far`。取 `none` 时，行为必须与 G1 的 OVN-B 完全一致。
- 新增三个状态：`VERIFY_MOVE`、`VERIFY_LOOK`、`VERIFY_WAIT`。流程如下：
  1. 在 `CHECK` 状态选中实例后：若 `verify_policy=none`，直接进入原有的 `approach()`；否则进入 `VERIFY_MOVE`。
  2. **VERIFY_MOVE**：按 2.3 节选出验证视点。通过 Nav2 的 `/navigate_to_pose` action 直接前往该视点，与探索动作的做法相同。**不要发布** `/goal_pose` 或 `/query_target_pose`，验证移动不计入发布次数。目标朝向设为朝向实例质心。单次移动超时 60 仿真秒。`static` 策略不移动，只原地转身朝向实例质心：优先调用 Spin，失败时退回 cmd_vel 匀速旋转，速度 0.35 rad/s。
  3. **VERIFY_LOOK**：到位后静止 1 仿真秒，然后发出验证请求，进入 `VERIFY_WAIT`。
  4. **VERIFY_WAIT**：等待验证结果，超时 10 仿真秒，超时按 `NO_EVIDENCE` 处理。
     - 结果为 `ACCEPT`：进入原有的 `approach()`。接近点的选取、发布和重试逻辑都不改。
     - 结果为 `REJECT` 或 `NO_EVIDENCE`：如果这个实例已用过的验证视点不到 **2** 个，就换下一个候选视点，回到 `VERIFY_MOVE`；否则调用 `reject_instance('verification_rejected')` 或 `reject_instance('verification_no_evidence')`，然后回到 `CHECK`。
     - 移动失败或者没有可用视点时，同样计为用掉一个视点。
- 验证相关的各个状态都受原有 240 仿真秒探索预算的约束，处理方式与 `EXPLORE` 相同。查询总预算（300 仿真秒）不变。
- 每次状态切换都要在 `/ovn/status` 中写明：策略、实例 id、视点坐标、视点序号和判定结果。
- **Spin 失败回退**（对所有策略统一生效）：`LOOK_AROUND` 中的 Spin action 如果返回失败或被拒绝，改用 cmd_vel 以 0.35 rad/s 匀速补完剩余角度。原来只在服务不可用时才回退，现在把动作失败也纳入回退条件。

### 2.3 验证视点选择 `planning.py` 新增函数

所有策略的候选点都按每 15° 采样一圈。只保留满足以下两点的候选：所在格子已知，且代价 < 253；从候选点到实例 AABB 最近点的连线上，除 AABB 内部外没有 lethal 格。这两条判断直接复用 `approach_points` 的写法。

| 策略 | 采样半径（m） | 额外条件 | 排序 |
|---|---|---|---|
| `static` | 不移动 | — | — |
| `near` | 1.0、1.25、1.5 | 无 | 离机器人由近到远 |
| `far` | 2.5、3.0、3.5、4.0 | 完整入画：在候选位姿下（机身朝向实例质心，相机相对机身的位姿取 TF 中的静态变换，内参取原配置），实例 AABB 的 8 个角点都在相机前方，且投影后距图像边缘都至少 10 px | 离机器人由近到远 |

- `far` 策略下，若所有候选都不满足完整入画，就退回到满足前两条的候选，按离机器人由近到远排序，并在状态中标记 `full_view=false`。
- 同一个实例的第二个视点，必须与第一个视点相距至少 1.0 m。

### 2.4 冻结参数汇总

| 参数 | 值 |
|---|---|
| τ、θ | 0.5、−0.10 |
| 每个视点的帧数 | 6 |
| 投影框匹配 IoU | 0.30 |
| 每个实例的视点上限 | 2 |
| 第二视点与第一视点的最小间距 | 1.0 m |
| 验证移动超时、验证等待超时 | 60、10 仿真秒 |
| 到位后静止时间 | 1 仿真秒 |
| far 完整入画的边距 | 10 px |
| 其余参数 | 与 G1 冻结表一致，证据规则用 OVN-B |

## 3. 开发与冒烟

- 只用 `table_rule_start_3` 的 seed 7。`far` 和 `near` 各跑 1 条，确认以下事件都出现在记录里：验证请求、6 帧验证记录、视点判定、拒绝后的再选、接受后的发布。
- 冒烟只用来修程序错误，不调整任何冻结数值。

## 4. 正式矩阵

- 起点 4 个：`rule_start_1`、`rule_start_3`（查 chair），`table_rule_start_1`、`table_rule_start_3`（查 table）。
- 种子 3 个：7、17、27。
- 实验臂 4 个：`verify_policy` 取 `none`、`static`、`near`、`far`。
- 共 4 × 3 × 4 = 48 条。批次运行器、看门狗、暖机流程、成功合同、v5 接触审计和评分器都与 G1 相同。`none` 臂必须在本批次中重新运行，不能沿用 G1 的数据。

## 5. 评分

- 沿用 G1 的成功合同和错发布规则：只要有一次发布的位置，距离最近的同类 visual 表面在 XY 平面上超过 1.5 m，这个回合就计为错发布。
- 每个回合还要记录：
  - 验证次数，以及各判定（ACCEPT、REJECT、NO_EVIDENCE）的次数；
  - 每次验证所针对实例的最近真值实例及其类别；
  - 验证总耗时（仿真秒）；
  - 首次发布时间；
  - 终止原因。

## 输出

目录：`indoor_benchmark_runs/aws_small_house/20261114_G3_验证视点闭环/`

| 内容 | 说明 |
|---|---|
| `code.diff` | `g3-verify` 相对于 `g1-ovn` 提交的完整差异 |
| `offline_visibility/` | 第 1 步的结果 |
| `runs/` | 每个回合的原始记录，包括 `record_dir` 中的 RGB 帧、`frames.jsonl`、`verify.jsonl` |
| `scores/episode_scores.csv` | 每回合一行：起点、种子、实验臂、结果、错发布、无发布、验证次数、各判定的次数、验证耗时、首次发布时间、路径长度、终止原因 |
| `scores/verifications.csv` | 每次验证一行：回合、实例 id、最近真值实例和类别、策略、视点序号、视点坐标、视点到实例的距离、full_view、判定、6 帧的 margin |
| `README.md` | 主结果表（按起点 × 实验臂，列出成功数、错发布数、无发布数）、失败分解、验证判定按真值类别的混淆表、运行命令；只写数据 |
