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
| [g40_5class_summary.csv](g40_5class_summary.csv) | 五类家具（chair/table/sofa/bed/shelf）受控网格与归档重投影汇总 | `20261122_G4.0_两阶段去相关信念与五类评测/A_five_class/summary_by_class.csv` |
| [g40_height_distance.csv](g40_height_distance.csv) | 1,187 对配对视点（0.36 m vs. 0.88 m）及全网格的高度 × 距离与截断机制汇总 | 同批次 `A_five_class/summary_height_distance.csv` |
| [g40_correlation.csv](g40_correlation.csv) | 四个数据源共 920 个六帧视点的组内相关系数 ICC(1,1) 与有效独立样本量 $N_{\text{eff}}$ | 同批次 `B_two_stage_belief/correlation.csv` |
| [g40_dev_ablation.csv](g40_dev_ablation.csv) | 逐帧对数几率累加、次序统计量、单侧延缓重访（Static-P0）与对称双界早停（Dir1/Dir3）离线消融汇总 | 同批次 `B_two_stage_belief/dev_ablation.csv` |
| [g40_spin_abort_recovery.csv](g40_spin_abort_recovery.csv) | 48 次转身中止事件的历史关键帧回溯明细 | 同批次 `B_two_stage_belief/spin_abort_recovery.csv` |
| [g40_calibration_vs_loio.csv](g40_calibration_vs_loio.csv) | 经验分位数校准与 7 维 L2 逻辑回归在视点 5 折与留一资产（LOIO）下的对比 | 同批次 `B_two_stage_belief/calibration_vs_loio.csv` |
| [g42_original_summary.csv](g42_original_summary.csv) | G4.2 Stage 3a(r2) 原场景 40 回合（G3.8 / 3a(r1) / 3a(r2)）分层与机制事件汇总 | `20261123_G4.2_转向与接近止损/stage3a_r2_formal/original_summary.csv` |
| [g42_heldout_summary.csv](g42_heldout_summary.csv) | G4.2 Stage 3b(r2) 第二次留出 v4–v6 共 72 回合（G3.8 vs. 3b(r2)）分层与机制事件汇总 | `20261123_G4.2_转向与接近止损/stage3b_r2_formal/heldout_summary.csv` |
| [g42_combined_summary.csv](g42_combined_summary.csv) | G4.2(r2) 合并 Stage 3a+3b 共 112 回合与分臂配对汇总及 McNemar 精确检验 | `20261123_G4.2_转向与接近止损/README.md` |
| [m1_analytical_vs_measured_truncation.csv](m1_analytical_vs_measured_truncation.csv) | M1 解析截断模型（$d_{\text{trunc}}, \phi_{\text{top}}$）与实测画面上边截断、接受率按类别×高度×距离对比 | `20261125_M1_几何不确定性离线验证/analytical_vs_measured_truncation.csv` |
| [m1_target_rejection_by_geo_zone.csv](m1_target_rejection_by_geo_zone.csv) | M1 几何退化区 vs. 可验区（`G1_analytical`、`G1_image_trunc`、`G2_15deg`、`G2_20deg`）漏拒率与感知拒绝率对比 | `20261125_M1_几何不确定性离线验证/target_rejection_by_geo_zone.csv` |
| [m1_abstain_blacklisting_simulation.csv](m1_abstain_blacklisting_simulation.csv) | M1 几何退化区不计入拉黑的离线多视角序列回放（M1 基线口径） | `20261125_M1_几何不确定性离线验证/abstain_blacklisting_simulation.csv` |
| [m1_closed_loop_blacklist_audit.csv](m1_closed_loop_blacklist_audit.csv) | M1 历史三批闭环 `static` 臂（148 回合）真目标与易混物感知拉黑审计 | `20261125_M1_几何不确定性离线验证/closed_loop_blacklist_audit.csv` |
| [m2_route_a_vs_route_b_comparison.csv](m2_route_a_vs_route_b_comparison.csv) | M2 真实状态机口径下基线、路线 A（硬门控）与路线 B（几何加权跨视角高斯递推融合）全量离线对比 | `20261125_M2_贝叶斯耦合更新离线对比/route_a_vs_route_b_comparison.csv` |
| [g43_hospital_summary.csv](g43_hospital_summary.csv) | G4.3 `aws_hospital` 零调参跨场景 12 回合（chair 8 + sofa 4）类别×臂与全体汇总及配对 McNemar 统计 | `aws_hospital/20261126_G4.3_医院跨场景多类闭环/stage2_formal/summary.csv` |
| [g43_hospital_episode_scores.csv](g43_hospital_episode_scores.csv) | G4.3 `aws_hospital` 12 回合逐回合闭环评分、接触审计与验证耗时 | `aws_hospital/20261126_G4.3_医院跨场景多类闭环/stage2_formal/episode_scores.csv` |
| [g43_hospital_wrong_publications.csv](g43_hospital_wrong_publications.csv) | G4.3 `aws_hospital` 错发布/未注册目标发布明细（`none` 臂误发医院病床 `CGMClassic_3`） | `aws_hospital/20261126_G4.3_医院跨场景多类闭环/stage2_formal/wrong_publications.csv` |
| [v2_vocabulary.json](v2_vocabulary.json) | 实验所用的 155 词复核词表 | `src/semantic_mapping/config/benchmark/small_house_g3_v2_20261114.json` |

上述实验批次分别位于原 Linux 机器的 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/`（G2h–G4.2、M1/M2）与 `/home/yk/ws/indoor_benchmark_runs/aws_hospital/`（G4.3）。原始截图、完整日志、仿真资产和代码快照没有包含在本目录。整理时未重新运行仿真或推理。
