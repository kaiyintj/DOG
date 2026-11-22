# G2h 执行指令：相机高度 × 距离扫描（2026-11-13）

在 Gazebo 中放置独立相机并采集图像，然后做离线推理和统计。不修改运行时代码，不跑导航闭环。
只做必要的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。

## 背景

论文主线定为四足低视角下的提交前验证。本任务测量两件事：相机离地高度和观察距离对目标检测、V2 验证判定的影响；以及这种影响与物体在画面中的可见程度有什么关系。G0 集合 B 的相机高度是 0.3572 m，本任务在此基础上增加高度这一维。

## 复用

以 G0 批次 `20261112_开放词汇检测离线门槛/scripts/` 为基础：
- 采集：`capture.py` 中集合 B 的流程，即 spawn/delete 独立相机，640×480，焦距与 G0 相同，俯仰为 0，稳定 1 个仿真秒后取图。每个位姿使用唯一的实体名。
- 位姿生成与可见点：`geometry.py`，以及 G0.1 修正后的遮挡几何。
- 投影：`projection.py`。
- 推理：`infer.py`，或 G2a 的 `vocab_infer.py`。
- 验证判定与 margin：G2e 的 `evaluate_gate.py`。

把以上脚本复制到新批次的 `scripts/` 下再修改，不要改动 G0 批次里的原文件。

## 步骤

1. **扫描对象**
   - 目标：G0 YAML 中的全部 12 个 chair/table 实例。
   - 易混家具：TVCabinet_01_001，以及世界文件中所有柜类、床头柜、鞋柜、餐边柜实例。按模型名匹配 `Cabinet`、`NightStand`、`ShoeRack`、`Sideboard`、`Drawer`，不区分大小写。实际纳入的清单写进 README。
2. **扫描位姿**
   - 相机高度 h ∈ {0.36, 0.50, 0.70, 0.88, 1.20} m。0.36 对应 Go2，0.88 对应 Habitat 常用设定，1.20 对应轮式平台或人眼。
   - 水平距离 d ∈ {1.0, 1.5, 2.5, 4.0} m，从实例原点算起。
   - 方位沿用 G0 `common.py` 的 `ANGLES`。
   - 相机朝向实例原点，俯仰为 0。
   - 排除规则沿用 G0：位于墙体或家具网格内的位姿排除；目标没有可见采样点的位姿排除。各类排除数量都要记录。每个位姿只取 1 帧。
3. **可见性真值**：对每个位姿，用 G0 的投影方法和 G0.1 的遮挡几何，计算该实例的以下量：
   - 可见采样点数；
   - 可见点外接框及其面积（px²）；
   - 外接框是否触及图像边缘（截断标记，分上、下、左、右四个方向）；
   - 竖直可见比例：可见点竖直跨度占实例高度的比例。
4. **推理**：每张图分别用 V0 和 V2 词表运行 M3，即 YOLO-World v2 L，置信度阈值 0.25。词表直接读取 G2a 的 `vocabularies.json`。
5. **判定**
   - 目标实例：用 G0 的规则判断 V0 是否命中，同组检测与可见点外接框的 IoU ≥ 0.30。命中时，用 G2e 的方法计算 V2 的硬标签判定和 margin，τ 取 0.3 和 0.5。
   - 易混家具：找出与可见点外接框 IoU ≥ 0.30 的 V0 chair 组或 table 组检测，记录其中最高分的那一个。如果存在，同样计算 V2 判定和 margin。

## 输出

目录：`indoor_benchmark_runs/aws_small_house/20261114_G2h_相机高度距离扫描/`

| 文件 | 内容 |
|---|---|
| `poses.jsonl` | 全部计划位姿，以及每个位姿是否排除和排除原因 |
| `frames/` | 图像和 `index.jsonl` |
| `visibility.csv` | `instance, role(target/confuser), class, h, d, azimuth, visible_points, bbox_area_px, trunc_top, trunc_bottom, trunc_left, trunc_right, vertical_visible_ratio` |
| `pred/V0.jsonl`、`pred/V2.jsonl` | 逐帧原始检测 |
| `gate.csv` | `instance, role, class, h, d, azimuth, tau, v0_hit, v0_label, v0_score, v2_top_label, v2_top_score, verdict, margin` |
| `summary_by_h_d.csv` | 按 (h, d, role, class) 汇总：位姿数、V0 命中或误检数，以及 τ=0.3 和 τ=0.5 下的 ACCEPT、REJECT、NONE 数 |
| `heatmap.png` | 四个 h × d 热力图：目标 V0 命中率、目标 V2 接受率（τ=0.5）、易混家具 V0 误检率、易混家具 V2 接受率（τ=0.5） |
| `README.md` | 运行命令、实际纳入的实例清单、排除统计、汇总表；只写数据 |
