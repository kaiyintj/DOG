# G3.7 执行指令：G3.6 闭环失败来源的离线诊断（2026-11-18）

只使用 G3.6 已归档的数据（`indoor_benchmark_runs/aws_small_house/20261117_G3.6_正式闭环/`），**不跑仿真，不改代码**。只做本文列出的统计。README 只记录数据，不写结论。

输出目录：`indoor_benchmark_runs/aws_small_house/20261118_G3.7_闭环失败诊断/`

## 1. 转身中止（`spin_aborted`）

G3.6 中，static 有 92 次、near 有 68 次验证以 `spin_aborted` 结束。

- 每次事件记录：
  - 回合、臂、实例 id、最近真值实例；
  - 发起转身时机器人的真值位姿；
  - 请求的转角；
  - 机器人到最近碰撞体的 XY 距离（用 G3.3 D 的 `grid.npz`，变体另按其 world 文件重新栅格化，方法相同）；
  - 转身中止前后 2 仿真秒内，Nav2 `behavior_server` 的日志行；
  - 该实例此前已发生的非感知失败次数。
- 中止原因按日志分类：`Collision Ahead`、`footprint not available`、其他。
- 另外统计一项：如果把"免转身"的角度阈值从 25° 提高到相机水平半视场减 5°（约 30°），这些事件中有多少会被免转身。
- 输出 `spin_aborted.csv`，并按"臂 × 世界 × 中止原因"汇总 `spin_aborted_summary.csv`。

## 2. v4、v5 中 `rule_start_1` 的视线失败

在 v4、v5 的 `rule_start_1` 中，none 和 static 6/6 以 `no_same_instance_line_of_sight` 结束；原场景同一起点 15/15 成功。

- 对 v4、v5 `rule_start_1` 的全部 18 条回合（3 臂 × 3 种子 × 2 个世界）：
  - 发布的目标点、选中实例及其最近真值；
  - 终止时机器人的真值位姿；
  - 成功合同使用的视线射线的起点和终点；
  - 被射线首先穿过的碰撞体名称，并注明它是否为 G3.5 新增的家具。
- 同样列出原场景 `rule_start_1` seed 7 三个臂的这些量，作为对照。
- 输出 `los_rule_start_1.csv`，并为每个世界出 1 张平面图：标出起点、目标、终点、射线和遮挡物。

## 3. table 查询的 `outside_radius`

- 对 G3.6 全部 table 查询回合中以 `outside_radius` 结束、且不是错发布的回合（static 13 条，none 和 near 合计 2 条）：
  - 发布的目标点；
  - 接近点选择函数返回的候选数及所选的接近点；
  - Nav2 的结束状态；
  - 终止时机器人的真值位姿；
  - 终止时到最近同类 visual 表面的 XY 距离，以及成功合同要求的距离阈值；
  - 目标实例的真值名称。
- 同样列出 G1 OVN-B 中 table 查询的成功回合，作为对照。
- 输出 `table_outside_radius.csv`。

## 4. 汇总表

README 中给出三张表，分别对应第 1、2、3 步，每张表都按"臂 × 世界"汇总。
