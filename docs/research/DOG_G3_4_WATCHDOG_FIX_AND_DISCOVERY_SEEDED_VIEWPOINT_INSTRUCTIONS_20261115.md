# G3.4 执行指令：看门狗修正、真实发现位姿受控对比、易混家具布局变体（2026-11-15）

分支沿用 `g3-verify`。只做本文列出的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。

以下内容**全部保持不变**：τ=0.5、θ=−0.10、每视点 6 帧、任一帧 ACCEPT 即判视点 ACCEPT、每实例 2 个视点、第二视点间距 ≥1.0 m、near/far 采样半径、far 完整入画边距 10 px、各项超时、中心点匹配规则、输入存活检查的 5.0 仿真秒与 2.0 墙钟秒阈值。

A、B、C 三部分彼此独立，可以并行。

## A. 看门狗修正（闭环）

G3.3 的 A1 显示，`/semantic_cloud` 唯一的订阅者是基准观测器，所以这一路不应决定回合是否终止。`/voxel_entropy_data` 被 `active_perception_node` 使用，所以 `ga_bsvm_node` 仍需保留。

### A1. 代码

1. `ga_bsvm_node.py` 和 `voxel_map.py` 撤回 G3.3 的改动（独立可视化定时器、`visualization_snapshot`、3 线程执行器），恢复为 G3.2 最终版本。
2. 给 `ga_bsvm_node` 增加启动参数 `publish_visualization_clouds`，默认 `true`。取 `false` 时，融合回调里不再生成和发布 `/semantic_cloud`、`/uncertainty_cloud`，其余逻辑（融合、熵数据、查询）不变。`ovn_sim.launch.py` 对所有 `verify_policy` 都传入 `false`。
3. 观测器对 OVN 用例的输入存活检查，改为以下几路：

   | 话题 | 新鲜度判定 |
   |---|---|
   | `/clock` | 距上次接收超过 2.0 墙钟秒 |
   | RGB、配准点云（`/cloud_registered_body`） | header 时间戳落后超过 5.0 仿真秒 |
   | `/ovn/observations` | 距上次接收超过 5.0 仿真秒（按观测器收到 `/clock` 的仿真时间计算） |

   OVN 用例的就绪条件改为"上述 4 路都已收到第一条消息"。非 OVN 用例的检查保持不变。终止原因命名为 `<话题简称>_not_fresh`。
4. G3.2 的计时记录保留。

### A2. 冒烟

跑与 G3.3 A3 相同的 6 条（`table_rule_start_1` 的 `none`，以及 `rule_start_3` 的 `static`，种子都是 7、17、27）。

- 报告每条的终态、终态仿真秒、v5 禁止接触记录数，以及整回合 `/clock` 接收间隔的最大值（标出最大间隔发生在查询发出之前还是之后）。
- 对本批和 G3.3 冒烟中有禁止接触的回合（含 G3.3 的 `none_table_rule_start_1_s17`），报告首次接触的时刻、接触的两个碰撞体、任务状态和速度来源。格式同 G3.1 的 `contacts.csv`。
- 只要有一条以输入存活检查结束，就停在 A2，附上最后 30 仿真秒的时序图和日志行。
- 不启动 48 条正式矩阵。

输出目录：`indoor_benchmark_runs/aws_small_house/20261115_G3.4_看门狗修正/`

## B. 真实发现位姿的受控对比（离线采集，不跑导航闭环）

G3.3 的 D 使用人工设定的 4–6 m 起点，易混家具只有 1 个"误发现"。本步改用闭环中机器人真实选中候选时的位姿。

### B1. 收集选中事件

- 来源：G3、G3.1、G3.2、G3.3 冒烟的全部回合（所有臂）。G1 如果有可用的实例 AABB，也纳入。
- 事件定义：任务管理器在 `CHECK` 状态选中一个实例的时刻，即其后进入 `VERIFY_MOVE`、static 转身，或 `none` 的 `approach()`。
- 每个事件记录：
  - 回合与臂；
  - 选中时刻机器人的世界真值位姿（与 G3 评分相同的对齐方法）；
  - 查询类别、实例 id、实例质心和 LiDAR AABB（取 `verify_request` 或实例地图记录）；
  - 最近 GT 实例、类别及 XY 距离（与 G3 评分相同的关联方法）；
  - 机器人到 AABB 质心的水平距离。
- 没有记录 AABB 的事件不纳入，按来源和臂计数。
- 去重：同一 GT 实例、位姿相差 <0.25 m 且偏航相差 <15° 的事件只保留一个，保留数与去重数都要报告。

### B2. 采集与判定

- 相机、栅格、6 帧抖动、视点函数、帧判定与视点判定全部复用 G3.3 D 的脚本和 `grid.npz`、`jitter.json`，不重写。
- 投影中心用**事件记录的 LiDAR AABB**，不用 GT AABB。
- 对每个事件，执行 static、near、far 三种策略，规则与 G3.3 D4 相同（static 视点 = 选中位姿朝向质心）。
- 在 static 视点（第一视点的 6 帧均值位姿）下，按 G2h 的方法额外记录：GT 可见采样点数、可见点外接框面积、四个方向的截断标记、竖直可见比例。
- **消融记录（只记录，不替换主规则）**：每个视点另算"6 帧中 ≥4 帧 ACCEPT 才判 ACCEPT，否则有 REJECT 判 REJECT"的判定，记为 `verdict_majority`。
- **找不到视点的原因**：near 或 far 没有可用视点时，按 G3.2 `verification_points` 的过滤顺序，记录采样点分别在哪一步被淘汰的数量（代价/未知、视线被挡、完整入画），以及是否触发了 `full_view=false` 的退回。

### B3. 输出

目录：`indoor_benchmark_runs/aws_small_house/20261115_G3.4_发现位姿受控对比/`

| 文件 | 内容 |
|---|---|
| `events.csv` | B1 的全部事件，含 `included`、`exclude_reason`、`dedup_kept` |
| `viewpoints.csv` | 列同 G3.3 D，另加 `verdict_majority`、`aabb_source`、可见性四项、找不到视点的淘汰计数 |
| `outcomes.csv` | 每个"事件 × 策略"一行：最终判定（主规则）和最终判定（多数帧规则） |
| `summary.csv` | 按 `policy × 真值组` 汇总。真值组分三组：查询同类且 GT 距离 ≤1.5 m、易混家具（G2h 登记的 5 个）、其他 |
| `summary_by_distance.csv` | 同上，再按选中时距离分为 <2.5、2.5–4、4–6、>6 m 四段 |
| `summary_by_truncation.csv` | 同上，再按 static 视点是否有任一方向截断分两组 |
| `paired.csv` | 同一事件上三种策略的最终判定，列出 static 与 far 不同、near 与 far 不同的全部行 |
| `mosaics/` | `paired.csv` 中每一行出 1 张拼图：各策略视点的 RGB、投影框、待验框、V2 最高分标签和 margin |
| `README.md` | 运行命令、事件纳入与去重统计、汇总表；只写数据 |

## C. Small House 易混家具布局变体（准备新的测试配置）

目前只有一个场景。本步在 Small House 中增加易混家具，生成布局变体，供后续闭环使用。

### C1. 可用模型清单

- 列出本机所有 Gazebo 模型路径（`GAZEBO_MODEL_PATH`、AWS Small House 自带模型、`~/.gazebo/models`）中，名称匹配 `Cabinet`、`NightStand`、`ShoeRack`、`Sideboard`、`Drawer`、`Shelf`、`TVStand`、`Stool`、`Bench`、`Ottoman`、`Dresser`、`Console`、`SideTable`、`EndTable`（不区分大小写）的模型。
- 每个模型记录：路径、碰撞体尺寸、高度，并在空场景中从 0.36 m 高、3 m 远处拍 1 张图。

### C2. 变体世界

- 生成 3 个变体世界 `small_house_confuser_v1/v2/v3.world`。每个变体在 4 个正式起点各自可达的房间内，加入 4–6 个 C1 中的易混家具。
- 放置要求：
  - 不压住或遮挡 G1 登记的 chair/table 实例的原位置；
  - 碰撞体之间、与墙之间至少留 0.8 m 通道；
  - 不放在 4 个起点 1.5 m 范围内。
- 每个变体在同一张平面图上画出新增家具的位置，并记录每件新增家具的名称和位姿。
- 每个变体用 `verify_policy=none`、`table_rule_start_3`、seed 7 跑 1 条冒烟，确认启动、暖机、查询、导航都能走通。报告终态，不评分。
- 新增家具登记为易混家具，写入一份与 G2h 登记格式相同的清单，供后续评分关联使用。

输出目录：`indoor_benchmark_runs/aws_small_house/20261115_G3.4_易混家具布局变体/`，world 文件放在该目录的 `worlds/` 下。

## 总输出

| 部分 | 目录 |
|---|---|
| A | `20261115_G3.4_看门狗修正/`（含 `code.diff`） |
| B | `20261115_G3.4_发现位姿受控对比/` |
| C | `20261115_G3.4_易混家具布局变体/` |

三部分完成后停止，不启动任何正式闭环矩阵。
