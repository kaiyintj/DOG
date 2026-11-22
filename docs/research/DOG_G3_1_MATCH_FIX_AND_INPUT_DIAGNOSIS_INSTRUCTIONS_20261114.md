# G3.1 执行指令：验证匹配规则修正、输入失效与接触排查（2026-11-14）

分支沿用 `g3-verify`。只做必要的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。
τ=0.5、θ=−0.10、每视点 6 帧、每实例 2 个视点、各视点半径与超时**全部保持不变**。

## 背景

G3 正式运行的 504 个验证帧中，419 帧（83%）判为 `NO_MATCH`。其中 330 帧在同一帧里确有同类 V0 检测，且投影框中心落在该检测框内，但 IoU 不足 0.30。原因是：实例 AABB 只来自框内抬升出的 LiDAR 点，投影后通常只覆盖物体的一部分（中位面积约 1640 px²），与完整检测框的 IoU 中位数只有 0.20。所以这是匹配规则的问题，不是验证判定的问题。本任务修改匹配规则，并在重跑前先排查两项与验证无关的异常。

## 1. 匹配规则修改（`detector.py` 验证模式第 2 步）

把"与投影框 IoU ≥ 0.30"改为：

- 取投影框中心点 c。在这一帧的 V0 检测里，找出类别组等于 `category`、且框包含 c 的检测，取分数最高的一个作为待验框。
- 若没有，这一帧记为 `NO_MATCH`。

其余步骤（V2 运行、τ、margin、θ、视点判定）不变。

## 2. 用 G3 已留存数据离线重放（不跑仿真）

数据：`indoor_benchmark_runs/aws_small_house/20261114_G3_验证视点闭环/runs/` 中每个回合的 `record_dir/frames.jsonl`（V0）与 `verify.jsonl`（投影框、V2 检测）。

- 对 G3 正式运行中每个已执行 6 帧的视点，用新匹配规则重算逐帧判定和视点判定。V2 margin 的计算复用 `evaluate_gate.py`，与运行时代码一致。
- 每个视点关联的真值实例和类别，沿用 G3 `scores/verifications.csv` 的 `nearest_gt_instance`、`nearest_gt_class` 和距离。
- 输出：
  - `replay/viewpoints.csv`：`case_id, request_id, strategy, nearest_gt_instance, nearest_gt_class, nearest_gt_distance_xy_m, distance_to_instance_m, old_verdict, new_verdict, n_no_match, n_accept, n_reject, n_none, margins`
  - `replay/summary.csv`：按 策略 × 真值类别（区分"查询同类且距离 ≤1.5 m"与"其他"两组）汇总新判定的 ACCEPT、REJECT、NO_EVIDENCE 数量。
  - 为全部新判定为 ACCEPT 但真值不是查询同类的视点，以及每个策略随机抽 3 个新判定为 REJECT 的视点，各出一张拼图：RGB 上画投影框、待验框和 V2 最高分标签。

## 3. 输入失效排查

G3 中 22/48 回合以 `input_failure` 结束（终止原因为 `semantic_not_fresh` 或 `clock_not_live`），按实验臂分别是 none 4、static 6、near 3、far 9。G1 为 3/28。

- 对这 22 条回合，从原始日志中整理以下内容：失效发生时刻、触发的具体检查及其阈值、此前 30 仿真秒内检测节点的处理帧率和单帧耗时、实时因子（RTF）、GPU 显存和利用率（如有记录）、当时任务管理器所处的状态。
- 同样的量，从 G3 中的成功回合各取 3 条作为对照。
- 检查第二个 YOLO-World 模型（V2）是否常驻 GPU，并检查它在非验证状态下是否也在运行。
- 输出 `diagnosis/input_failure.csv` 和 `diagnosis/README.md`，只写数据。
- 如果确认是代码问题（例如第二个模型在非验证时也在运行，或者阻塞了检测线程），就修复，并把修改写进 `code.diff`。不得修改任何失效判定阈值。

## 4. 禁止接触排查

`table_rule_start_1` 四个臂都出现了大量 v5 禁止接触记录（none 臂 13528 条），`static_table_rule_start_3_s27` 有 65992 条。G1 在同一起点为 0。

- 对每个有禁止接触的回合，记录：首次接触的时刻、接触对象（两个碰撞体的名字）、当时任务管理器所处的状态、当时发出的速度指令来源（Nav2 还是 cmd_vel 匀速回退），以及接触时机器人的位姿。
- 对比 G1 与 G3 在该起点的启动参数和暖机过程是否一致。
- 输出 `diagnosis/contacts.csv`。如果确认是 G3 新增代码引起的（例如 Spin 回退的 cmd_vel 在 Nav2 运行时仍在发出），就修复。

## 5. 重跑正式矩阵

完成第 1、3、4 步的代码修改后，按 G3 原矩阵（4 起点 × 3 种子 × 4 臂，共 48 条）全部重跑，`none` 臂也要重跑。评分、输出格式与 G3 相同。

## 输出

目录：`indoor_benchmark_runs/aws_small_house/20261114_G3.1_匹配修正与重跑/`

| 内容 | 说明 |
|---|---|
| `code.diff` | 相对 G3 运行代码的差异 |
| `replay/` | 第 2 步 |
| `diagnosis/` | 第 3、4 步 |
| `runs/`、`scores/` | 第 5 步，格式同 G3 |
| `README.md` | 各步汇总表与运行命令；只写数据 |
