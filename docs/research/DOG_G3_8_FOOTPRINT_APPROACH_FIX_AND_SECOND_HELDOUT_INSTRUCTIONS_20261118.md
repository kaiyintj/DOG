# G3.8 执行指令：Spin 足迹不可用、接近点距离、第二次留出检验（2026-11-18）

分支沿用 `g3-verify`，以 G3.6 运行代码为基础。只做本文列出的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。

以下内容**全部保持不变**：τ=0.5、θ=−0.10、每视点 6 帧、≥4 帧 ACCEPT 才判视点 ACCEPT、每实例 2 个视点、非感知失败冷却规则、25° 免转身阈值、near 采样半径、中心点匹配、输入存活阈值、成功合同（1.5 m）、错发布规则、v5 接触审计、Nav2 的碰撞检查本身（`Collision Ahead` 仍然生效）。

输出目录：`indoor_benchmark_runs/aws_small_house/20261118_G3.8_修正与第二次留出/`

## A. Spin 的 `Current footprint not available`

G3.7 中，160 次转身中止里有 156 次的原因是 `footprint not available`，只有 4 次是 `Collision Ahead`。

### A1. 定位

- 在本机安装的 Nav2 Humble 中，找到 `behavior_server` 打印 `Current footprint not available` 的源码位置，写明触发它的具体条件（例如没有收到足迹消息、足迹消息过期、TF 变换超时等），以及相关的参数名与当前取值。
- 从 G3.6 的 3 条有中止的回合中，取中止前后 2 仿真秒内的足迹话题（如有归档）或相关 TF 日志，说明当时满足的是哪个条件。
- 输出 `footprint/README.md`。

### A2. 修正

- 只通过 Nav2 配置修正（例如足迹的发布方式或频率、`behavior_server` 或代价地图的 TF 容差），让足迹在仿真 RTF 约 0.4 时可用。
- 不关闭、也不绕过 Spin 的碰撞检查，不改用 cmd_vel 回退。
- 修改写进 `code.diff`（含 Nav2 参数文件的差异），所有臂都使用修改后的参数。

## B. 接近点距离

G3.7 中，table 查询的 13 条 `outside_radius` 都是 Nav2 返回 SUCCEEDED 后，终点距最近 table visual 表面 1.61–1.99 m（成功半径为 1.5 m）；G1 中成功的那条是 1.20 m。现有 `approach_points` 在实例**质心**周围 0.8、1.0、1.2 m 处采样。

### B1. 诊断（用 G3.6 存档，不跑仿真）

对上述 13 条，以及 v4、v5 `rule_start_1` 中 none 和 static 的 12 条回合，记录：
- 实例质心和 LiDAR AABB；
- 质心到最近同类 GT visual 表面的 XY 距离；
- 所选接近点到质心、到 AABB 最近点、到 GT 表面的距离；
- Nav2 终点到所选接近点的距离。

对 v4、v5 `rule_start_1` 的回合，还要列出原场景同起点、同种子所选的接近点是否落在 G3.5 新增家具的碰撞体或膨胀区内。输出 `approach/diagnosis.csv`。

### B2. 修正

- 把 `approach_points` 改为从 **AABB 边界**向外计算距离：采样点取 AABB 的 XY 矩形向外偏移 0.5、0.7、0.9 m 的轮廓，每条轮廓按 15° 方位从质心射出求交。
- 代价和视线的判断方式与现有 `radial_points` 相同，排序不变（离机器人由近到远）。
- `verification_points` 不改。
- 所有臂都使用修改后的接近点。修改写进 `code.diff`。

### B3. 记录

- 每次 `approach()` 都把候选点数量、所选接近点，以及当时的全局代价地图（`.npz`，含原点和分辨率）写进回合目录。

## C. 冒烟

用 A、B 修改后的代码跑以下 6 条：

| 世界 | 起点 | 臂 | 种子 |
|---|---|---|---|
| 原场景 | `rule_start_3` | `static` | 7、17 |
| 原场景 | `table_rule_start_3` | `static` | 7 |
| 原场景 | `table_rule_start_1` | `none` | 7 |
| v4 | `rule_start_1` | `static` | 7 |
| v5 | `rule_start_1` | `none` | 7 |

- 报告每条的终态，以及所有 Spin 的结果（成功、Collision Ahead、footprint not available、其他）。
- 对每次发布，报告终点到最近同类 visual 表面的距离。
- 冒烟只用于修程序错误，不调整任何数值。

## D. 正式闭环

| 集合 | 世界 | 起点 | 种子 | 臂 | 回合数 |
|---|---|---|---|---|---|
| 开发集 | 原场景 | 4 个正式起点 | 7、17、27、37、47 | `none`、`near`、`static` | 60 |
| 第二次留出 | v4、v5、v6 | 4 个正式起点 | **37、47、57** | `none`、`near`、`static` | 108 |

- 运行顺序、基础设施失败重跑规则、原场景跑完后的门槛、评分与输出格式，都与 G3.6 相同。
- 输出目录：`20261118_G3.8_修正与第二次留出/formal/`
