# 相关文献与方法定位

以下为与当前目标复核方案较接近的论文。发表状态按本次写作资料整理时可核对的信息记录，投稿前应再次核对。

## TriHelper

**TriHelper: Zero-Shot Object Navigation with Dynamic Assistance**，2024 IEEE/RSJ International Conference on Intelligent Robots and Systems（IROS）。方法设计碰撞、探索和检测三个辅助模块，其中 Detection Helper 通过视觉语言模型复核当前 RGB 图像中的目标。该工作说明基于当前画面的目标复核已有先例。当前研究需要具体说明低机位发现位置、复核位置与后续目标提交的关系。[论文](https://arxiv.org/abs/2403.15223) · [DOI](https://doi.org/10.1109/IROS58592.2024.10802670)

## ApexNav

**ApexNav: An Adaptive Exploration Strategy for Zero-Shot Object Navigation with Target-centric Semantic Fusion**，IEEE Robotics and Automation Letters，2025。方法在语义线索不同的情况下切换探索策略，并融合目标与相似物体的多帧语义证据。它同时提供策略创新与证据融合设计的例子。[论文](https://arxiv.org/abs/2504.14478)

## AECNav

**AECNav: Active Evidence Consolidation for Efficient Zero-Shot Open-Vocabulary Object Navigation**，arXiv 预印本，2026。方法比较目标和易混类别得分，将检测反投影到三维实例，并利用几何重叠、检测与漏检证据更新实例置信度。因此目标组与非目标组的得分比较、几何关联都已有先例。[论文](https://arxiv.org/abs/2608.10817)

## OpenBelief-Nav

**OpenBelief-Nav: Evidence-Preserving Object Memory for Open-Vocabulary Language-Guided Navigation**，arXiv 预印本，2026。其物体记忆保留语义观测，并在机器人抵达候选后检查可见性、语义匹配和局部检测与地图候选的几何重叠。它是讨论候选实例绑定时的重要近邻工作。[论文](https://arxiv.org/abs/2608.13923)

## CLOSER

**CLOSER: Evidence-Aware Active Visual Verification for Embodied Object-Goal Navigation**，arXiv 预印本，2026。方法追踪候选，融合多视角证据并判断证据是否充分，证据不足时使用训练得到的策略主动靠近。作者报告过相邻实例间的跟踪切换。本文的 near 臂为预设距离（1.0–1.5 m）的靠近复核，不能声称直接实现或完整复现了 CLOSER。同时，本文 G4.0 A 的 1,187 对 0.36 m vs. 0.88 m 严格配对视点实验从相机几何角度揭示了“主动靠近验证”在低机位四足平台上的物理失效边界：0.88 m 高度下抵近至 1.0–1.5 m 仍能保持高接受率，但 0.36 m 高度下抵近至 1.0–1.5 m 会引起严重的画面上边截断（`chair` 1.0 m 上边截断率 100%，接受率从 0.88 m 的 75.8% 跌至 37.9%；`bed` 1.5 m 从 100% 跌至 0%）或退化为仰视桌底视角（`table` 1.5 m 接受率 0.0%，而 4.5 m 处达 41.0%），且闭环中额外近距离机动显著推高了验证耗时（中位数 62.2–72.0 s vs. 原地复核 9.4–13.6 s）。[论文](https://arxiv.org/abs/2610.28476)

## 待验证的问题

旧实验中曾观察到候选位置与复核检测框关联到邻近家具的情况。让候选与邻近物体竞争同一观测的归属，可能减少这类错误，但尚未核实它在最终系统错误中的比例，也尚无该方案的闭环结果。OpenBelief-Nav 已有语义与几何一致性检查，AECNav 也使用实例重叠，后续若研究这条方向，需要与这些方法明确区分。
