# G3.3 执行指令：输入链修正、受控视点对比与闭环重跑（2026-11-15）

分支沿用 `g3-verify`，以 G3.2 最终代码为基础（含中心点匹配、V2 独立线程、`LOOK_AROUND` 回退恢复 G1 写法）。只做本文列出的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。

以下内容**全部保持不变**：τ=0.5、θ=−0.10、每视点 6 帧、任一帧 ACCEPT 即判视点 ACCEPT、每实例 2 个视点、第二视点间距 ≥1.0 m、near/far 采样半径、far 完整入画边距 10 px、各项超时、中心点匹配规则、`semantic_not_fresh` 的 5.0 仿真秒与 `clock_not_live` 的 2.0 墙钟秒阈值。

本任务分 A、B、C、D 四部分。D 不依赖 A，可以在 A 之前或与 A、C 同时进行。

## A. 输入链修正

### A1. 确认语义建图节点的输出有没有被使用

G3.2 时序记录显示，`ga_bsvm_node` 有回调耗时 6457 ms，其中语义与不确定性点云的生成和发布占 6051 ms。失效前 `/semantic_cloud` 停发，`semantic_not_fresh` 随即触发。OVN 的 detector 和 task_manager 都不订阅 `/semantic_cloud`。

- 用 `ovn_sim.launch.py` 启动一条 `none` 回合，在查询发出后执行 `ros2 topic info -v`，列出 `ga_bsvm_node` 所发布的每个话题的全部订阅者。
- 同时列出 Nav2 全局、局部代价地图的观测源话题。
- 输出 `infra/consumers.md`：表中每行写话题、发布者、订阅者节点名、订阅者是否属于 OVN 方法、Nav2 或基准观测器。

### A2. 修正

- **如果除基准观测器外没有任何节点使用 `ga_bsvm_node` 的输出**：
  - 在 OVN 实验（`ovn_sim.launch.py`，全部 `verify_policy`）中不再启动 `ga_bsvm_node`。
  - 观测器对 OVN 用例的输入存活检查改为检查以下几路：`/clock`、RGB、配准点云，以及 detector 发布的 OVN 观测话题。阈值仍为 5.0 仿真秒，`/clock` 仍为 2.0 墙钟秒。
  - 原来依赖语义点云的就绪条件（readiness），对 OVN 用例改为"上述几路都已收到第一条消息"。
- **如果 OVN 方法或 Nav2 用到了其中某一路**：保留节点，只把可视化点云的生成和发布从融合回调中移到独立的定时器和回调组，融合逻辑和发布内容不变。若被使用的正是 `/semantic_cloud` 本身，就停下，报告订阅者，不做修改。
- 两种情况都写入 `code.diff`，并在 `infra/consumers.md` 末尾注明采用了哪一种。
- G3.2 加的计时记录保留，继续写 `timing.jsonl`。

### A3. 冒烟

用 A2 后的代码，跑以下 6 条，批次运行器、暖机、看门狗都与 G3.2 相同：

| 起点 | 策略 | 种子 |
|---|---|---|
| `table_rule_start_1` | `none` | 7、17、27 |
| `rule_start_3` | `static` | 7、17、27 |

- 报告每条的终态、终态仿真秒、v5 禁止接触记录数，以及整回合 `/clock` 接收间隔的最大值。
- 只要有任何一条以 `semantic_not_fresh`、`clock_not_live` 或其他输入存活检查结束，就停在 A3，附上该回合最后 30 仿真秒的时序图和对应日志行，不进入 C。

## B. 基础设施失败的重跑规则（从 C 开始生效）

C 中各臂统一执行以下规则：

- **基础设施失败**指以下终态：`startup_timeout`、所有输入存活检查（`semantic_not_fresh`、`clock_not_live` 及 A2 新增的检查）、启动前端口占用、批次外层进程退出导致缺少终态文件。
- 遇到基础设施失败，就用同一用例、同一种子重跑，每条最多再跑 2 次。
- 记分用第一个不是基础设施失败的尝试。3 次全是基础设施失败，就记为 `infra_failure`：不计入成功率分母，单独列出。
- 导航失败、`outside_radius`、`exploration_exhausted`、`no_target`、`no_same_instance_line_of_sight`、`UNVERIFIED` 以及禁止接触，**都不属于**基础设施失败，不重跑。
- 每次尝试都保留在 `runs/` 中。`scores/attempts.csv` 记录：用例、种子、尝试序号、终态、是否属于基础设施失败、是否用于记分。

## C. 闭环正式矩阵重跑

A3 通过后进行。

- 矩阵、批次运行器、暖机、OVN-B 证据、Nav2 参数、v5 接触审计、成功合同和错发布规则都与 G3 相同：4 起点 × 3 种子 × 4 臂，共 48 条，`none` 臂重新运行。
- 输出格式与 G3.1 相同，另加 B 中的 `scores/attempts.csv`。
- 主结果表中，每格同时列出记分回合数和 `infra_failure` 数。
- 输出目录：`indoor_benchmark_runs/aws_small_house/20261115_G3.3_闭环重跑/`

## D. 受控视点对比（离线采集，不跑导航闭环）

用独立相机，在大量"候选实例 × 接近方向"上，复现 `static`、`near`、`far` 三种策略各自会选的验证视点和判定结果。这一步的目的是在不受导航和基础设施影响的情况下，给出样本量足够的策略对比。

### D1. 复用

- 采集、投影、遮挡几何、推理沿用 G2h 批次 `20261114_G2h_相机高度距离扫描/scripts/`：独立相机，640×480，水平视场 1.2217 rad，稳定 1 仿真秒后取图。复制到新批次再改，不要改动 G2h 原文件。
- 视点选择直接调用 `semantic_mapping/runtime/ovn/planning.py` 中 G3.2 版本的验证视点函数，不重写。
- 帧判定、视点判定、margin 直接调用 G3.2 运行时代码（`verification.py` 中的 `verify_frame` 和视点判定），V2 词表与 τ、θ 与闭环相同。

### D2. 代价地图

- 从 Small House 世界文件生成栅格：分辨率与 Nav2 全局代价地图相同，原点和尺寸覆盖整座房屋。凡碰撞体与 Nav2 障碍层高度范围（取 G1 的 Nav2 参数文件）相交的格子，记为 lethal（254）。再按 Nav2 参数中的膨胀半径和代价衰减系数生成膨胀代价。所有格子都视为已知。
- 输出 `grid.png` 和 `grid.npz`。

### D3. 对象与接近起点

- 对象与 G2h 相同：12 个 chair/table 目标，加上 5 个易混家具（`NightStand_01_001`、`NightStand_01_002`、`KitchenCabinet_01_001`、`ShoeRack_01_001`、`TVCabinet_01_001`）。
- 接近起点：以实例原点为中心，方位每 45° 取一个（共 8 个），距离按 5.0、6.0、4.0 m 的顺序取第一个满足以下两条的点：所在格子代价 < 253；从相机位置到实例可见采样点至少有 1 个可见点（G0.1 遮挡几何）。8 个方位都不满足的，记入排除表。
- 相机高度取 Go2 相机在 TF 中的高度，俯仰取 Go2 相机在 TF 中的静态俯仰，与 G3 闭环一致（不是 G2h 的 0 俯仰）。
- 在起点朝向实例质心取 1 帧，跑 V0：
  - 目标实例：投影中心落在某个与实例同类的 V0 框中，视为"发现"，查询类别取实例类别。
  - 易混家具：投影中心落在某个 chair 组或 table 组的 V0 框中，视为"误发现"，查询类别取该框所属类别组（两组都有就各算一次）。
  - 未被发现的起点只计数，不再往下做。

### D4. 三种策略的视点与判定

对每个"发现"或"误发现"，分别执行：

| 策略 | 视点 |
|---|---|
| `static` | 第 1 视点就是起点位姿 |
| `near` | 以起点为机器人位置，调用 near 视点函数，按其排序取第 1 视点；未 ACCEPT 时取满足 ≥1.0 m 间距的第 2 视点 |
| `far` | 同上，用 far 视点函数，并记录 `full_view` 标记 |

- `static` 的第 2 视点与闭环一致：原地再转身一次，即仍取起点位姿。
- 实例 AABB 取世界文件中的 visual AABB，投影中心按这个 AABB 计算。这一点与闭环使用 LiDAR AABB 不同，需要在 README 中注明。
- **每个视点 6 帧**：先从 G3 和 G3.1 正式运行的 `verify.jsonl` 中，统计同一视点 6 帧之间相机位置和偏航的变化（相对 6 帧均值的偏差）。取偏航偏差的 6 个分位数（1/12、3/12、…、11/12），和位置偏差的同一组分位数，依次加到这 6 帧上，各取 1 帧图像。统计结果写入 `jitter.json`。
- 每个视点按闭环规则得出视点判定。每个"发现"按 2 视点规则得出该策略的最终结果：`ACCEPT`（会发布）、`REJECT`、`NO_EVIDENCE`（含无可用视点）。
- 视点代价、视点到最近碰撞体的 XY 距离、视点水平距离都要记录。

### D5. 输出

目录：`indoor_benchmark_runs/aws_small_house/20261115_G3.3_受控视点对比/`

| 文件 | 内容 |
|---|---|
| `grid.png`、`grid.npz` | D2 |
| `starts.csv` | `instance, role, class, azimuth, start_x, start_y, start_distance, excluded, exclude_reason, discovered, query_class, v0_score` |
| `viewpoints.csv` | `instance, role, class, azimuth, query_class, policy, viewpoint_index, x, y, distance_m, cost, nearest_collision_m, full_view, n_no_match, n_accept, n_reject, n_none, margins, verdict` |
| `outcomes.csv` | 每个"发现 × 策略"一行：`instance, role, class, azimuth, query_class, policy, final_verdict, viewpoints_used` |
| `summary.csv` | 按 `policy × role × class` 汇总：发现数，以及最终 ACCEPT、REJECT、NO_EVIDENCE 的数量 |
| `paired.csv` | 同一个"发现"上三种策略最终结果的配对表，列出 near 与 far 结果不同的全部行 |
| `mosaics/` | near 与 far 结果不同的"发现"，每个出 1 张拼图：两种策略各自的视点 RGB、投影框、待验框、V2 最高分标签和 margin |
| `jitter.json` | D4 的帧间偏差统计 |
| `README.md` | 运行命令、纳入与排除统计、汇总表；只写数据 |

## 总输出

| 部分 | 目录或文件 |
|---|---|
| A | `20261115_G3.3_闭环重跑/infra/consumers.md`、`infra/smoke/`、`code.diff` |
| B、C | `20261115_G3.3_闭环重跑/runs/`、`scores/`、`README.md` |
| D | `20261115_G3.3_受控视点对比/` |

A3 未通过时，C 不启动，D 照常完成。
