# 写作数据说明

本目录是原始实验结果的小型便携副本。CSV 可用 Excel 或其他表格工具打开，原始记录以对应实验批次为准。文件中的 `source` 等字段可能指向原 Linux 工作区文件。

| 文件 | 内容 | 原始批次 |
| --- | --- | --- |
| [g2h_by_height_distance.csv](g2h_by_height_distance.csv) | 相机高度、距离、类别分组的检测与验证汇总 | `20261114_G2h_相机高度距离扫描/summary_by_h_d.csv` |
| [g34_viewpoint_summary.csv](g34_viewpoint_summary.csv) | 121 个候选事件、不同验证视点策略的汇总 | `20261115_G3.4_发现位姿受控对比/summary.csv` |
| [g34_by_distance.csv](g34_by_distance.csv) | 受控对比的距离分组 | 同批次 `summary_by_distance.csv` |
| [g34_by_truncation.csv](g34_by_truncation.csv) | 受控对比的截断分组 | 同批次 `summary_by_truncation.csv` |
| [g34_ablation_summary.csv](g34_ablation_summary.csv) | V0 复看、任一帧、单帧和多数帧消融汇总 | 同批次 `ablation/ablation_summary.csv` |
| [g34_event_outcomes.csv](g34_event_outcomes.csv) | 受控比较的逐事件结果 | 同批次 `outcomes.csv` |
| [g36_by_world.csv](g36_by_world.csv) | 第一次留出各世界与各臂汇总 | `20261117_G3.6_正式闭环/scores/summary_by_world_arm.csv` |
| [g36_episodes.csv](g36_episodes.csv) | 第一次留出及其开发集的逐回合结果 | 同批次 `scores/episode_scores.csv` |
| [g38_by_world.csv](g38_by_world.csv) | 开发集和第二次留出各世界与各臂汇总 | `20261118_G3.8_修正与第二次留出/formal/scores/summary_by_world_arm.csv` |
| [g38_episodes.csv](g38_episodes.csv) | 第二次留出及其开发集的逐回合结果 | 同批次 `formal/scores/episode_scores.csv` |
| [g39_by_world.csv](g39_by_world.csv) | 第三次留出 P0、P1 与 none 汇总 | `20261119_G3.9_层级划分与保形校准/D_heldout3/scores/summary_by_world_arm.csv` |
| [g39_episodes.csv](g39_episodes.csv) | 第三次留出逐回合结果 | 同批次 `D_heldout3/scores/episode_scores.csv` |
| [v2_vocabulary.json](v2_vocabulary.json) | 实验所用的 155 词复核词表 | `src/semantic_mapping/config/benchmark/small_house_g3_v2_20261114.json` |

上述实验批次位于原 Linux 机器的 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/`。原始截图、完整日志、仿真资产和代码快照没有包含在本目录。整理时未重新运行仿真或推理。
