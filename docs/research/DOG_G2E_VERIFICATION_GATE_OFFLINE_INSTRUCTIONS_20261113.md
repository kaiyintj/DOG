# G2e 执行指令：提交前验证规则的离线评估（2026-11-13）

只做离线分析，**不做新推理**，只用 G2a 已保存的逐帧预测。不修改运行时代码，不跑闭环。
只做必要的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。

## 背景

计划在发布 goal 前加一步验证。平时检测仍用 V0 词表，以保证召回。对选中的候选，再用 V2 词表（V0 + ADE20K-150）检测一次：如果和候选框重叠的最高分标签仍是目标类，就接受；如果变成了别的类，就拒绝。本任务用已有数据统计这条规则在真目标和误检上分别会做出什么判定。

## 输入

- G2a 批次目录：`indoor_benchmark_runs/aws_small_house/20261113_G2a_词表与排序回放/`
  - `pred/V0.jsonl`、`pred/V2.jsonl`：220 帧，每帧包含 `frame_id` 和 `detections`，每个检测有 `box`、`score`、`label`。
  - `tvcabinet_gt.jsonl`：TVCabinet_01_001 每帧的真值框。
  - `vocabularies.json`：三种词表。
- G0 的 chair/table 真值、提示词到类别组的映射、评分器：`20261112_开放词汇检测离线门槛/scripts/score.py`。真值匹配规则直接复用该评分器的函数或逻辑，不重写。

## 步骤

1. **建立待验证检测集合**：取 `pred/V0.jsonl` 中所有标签映射到 chair 组或 table 组的检测（置信度 ≥ 0.25），按 G0 评分器的规则给每个检测打上以下类型之一：
   - `TP`：与同组真值框 IoU ≥ 0.30。
   - `FP`：与同组所有有效真值框的最大 IoU < 0.10。
   - `FP_TVCABINET`：table 组检测，且与该帧 TVCabinet 真值框的 IoU ≥ 0.30。这类检测同时也属于 FP，单独列出来统计。
   - `IGNORE`：不属于以上任何一类。只计数，不参与后续统计。
2. **V2 判定**：对每个待验证检测，在同一帧 `pred/V2.jsonl` 中找出与它 IoU ≥ τ 的所有检测，τ 分别取 0.3 和 0.5，各算一遍。
   - `ACCEPT`：重叠检测中得分最高者的标签映射到与原检测相同的类别组。
   - `REJECT`：得分最高者的标签映射到其他类别组，或者属于 V2 新增的非目标类。
   - `NONE`：没有重叠检测。
   - 另外记录得分差 `margin`：重叠检测中同组标签的最高分减去其他标签的最高分。某一侧没有检测时，按 0 分计算。
3. **按距离分层**：B 组帧名中包含距离，取值为 d1.5、d2.5、d4.0；A 组记为 `A`。按距离分别统计 TP 的判定结果。
4. **重复帧**：B 组 `_1` 和 `_2` 两帧的预测可能完全相同。统计这样的成对帧有多少，并且每张汇总表都给出两种口径：原始计数，以及把预测相同的成对帧合并为一帧后的计数。

## 输出

目录：`indoor_benchmark_runs/aws_small_house/20261113_G2e_验证规则离线评估/`

| 文件 | 内容 |
|---|---|
| `gate_detections.csv` | `frame_id, set, distance, v0_label, group, v0_score, type, tau, v2_top_label, v2_top_score, verdict, margin` |
| `gate_summary.csv` | `tau, group, type, n, n_accept, n_reject, n_none, dedup` |
| `gate_by_distance.csv` | 仅含 TP：`tau, group, distance, n, n_accept, n_reject, n_none, dedup` |
| `margin_hist.png` | τ = 0.3 时 TP、FP、FP_TVCABINET 三类检测的 margin 分布，按 chair 和 table 分两个子图 |
| `README.md` | 运行命令、脚本路径、汇总表；只写数据 |

脚本放在批次目录的 `scripts/` 下。
