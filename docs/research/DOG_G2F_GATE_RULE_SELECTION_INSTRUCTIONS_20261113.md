# G2f 执行指令：验证规则的阈值扫描与实例级统计（2026-11-13）

只做离线分析，**不做新推理**。不修改运行时代码，也不跑闭环。
只做必要的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。

## 背景

G2e 用的规则是单帧硬标签：V2 中重叠检测的最高分标签属于目标组，就判为接受。本任务把这条规则换成 margin 阈值，并按实例和视角汇总判定结果，用来确定 G3 要冻结的规则参数。

## 输入

- G2a 预测：`20261113_G2a_词表与排序回放/pred/V0.jsonl`、`pred/V2.jsonl`。
- G2e 结果：`20261113_G2e_验证规则离线评估/gate_detections.csv`，以及该批次 `scripts/evaluate_gate.py` 中的匹配与 margin 计算逻辑。直接复用这些代码，不要重写。
- G0 真值：`20261112_开放词汇检测离线门槛/gt_boxes.jsonl`，提供实例 id。
- 电视柜真值：`20261113_G2a_词表与排序回放/tvcabinet_gt.jsonl`。
- 帧集合：沿用 G2e 去重后的 182 帧。

## 步骤

1. **补充实例 id**：在 G2e 的逐检测结果上增加一列 `gt_instance`。
   - TP：填匹配到的真值实例 id，即 IoU 最大的那个。
   - FP_TVCABINET：填 `TVCabinet_01_001`。
   - 其他 FP：填 `FP@<frame_id>#<序号>`。
2. **视角编号**：增加一列 `viewpoint`。
   - B 组：取帧名中的 `<实例>_d<距离>_az<方位>` 部分。
   - A 组：取帧名中去掉末尾帧号的序列名，例如 `rule_start_3`，再拼上帧号除以 6 取整的结果，即每 6 帧算一个视角。
3. **margin 阈值扫描**：τ 取 0.3 和 0.5，θ 从 −0.50 到 +0.30，步长 0.05。逐检测判定规则：
   - NONE（没有重叠检测）一律判为不接受；
   - 其余情况，margin ≥ θ 判为接受。

   按 τ、θ、类别组、类型汇总接受数和总数；TP 再按距离分层（A、d1.5、d2.5、d4.0）汇总。
4. **实例级统计**：对每个 `gt_instance` 和每个 `viewpoint`，只要该视角下有任意一帧被接受，就记为该视角接受。在以下参数组合下，输出每个实例的视角总数和接受视角数：
   - τ ∈ {0.3, 0.5}
   - θ ∈ {−0.30, −0.20, −0.10, 0.00}
   - 硬标签规则（即 G2e 的规则），作为对照。

   其他 FP 每条检测各自就是一个实例、一个视角，汇总时只给出合计数。

## 输出

目录：`indoor_benchmark_runs/aws_small_house/20261113_G2f_验证规则阈值与实例统计/`

| 文件 | 内容 |
|---|---|
| `detections_with_instance.csv` | 在 G2e 逐检测 CSV 的基础上加 `gt_instance, viewpoint` 两列，并把 NONE 的 margin 置空 |
| `theta_sweep.csv` | `tau, theta, group, type, distance, n, n_accept`。distance 取 `all` 时为全体，其余为各距离分层 |
| `instance_level.csv` | `tau, rule, theta, group, gt_instance, type, n_viewpoints, n_viewpoints_accept` |
| `theta_sweep.png` | 横轴为 θ，纵轴为接受率。τ=0.3 和 τ=0.5 各画一个子图，曲线分 chair-TP、chair-FP、table-TP、table-FP、FP_TVCABINET 五条 |
| `README.md` | 运行命令、脚本路径、汇总表；只写数据 |

脚本放在批次目录的 `scripts/` 下。
