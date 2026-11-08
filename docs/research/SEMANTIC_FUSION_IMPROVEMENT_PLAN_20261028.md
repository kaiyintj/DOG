# 先验匹配阴性结果之后：语义融合的可行改进路线

日期：2026-10-28（Asia/Taipei）。本文按 `research` 技能查阅一手论文、作者代码并核对本地数据。**交付是方法选择与实验设计；候选尚未实现，未产生新的性能结果。** 既有诊断见 [10 月 26 日审查及 28 日补充](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)，语义建图文献的逐项依据见 [一手方法附录](SEMANTIC_FUSION_PRIMARY_METHODS_20261028.md)。

## 1. 结论与推荐顺序

**有可行路线。优先把类别融合、证据支持量、预测正确性评分拆开，再验证视角分组和权重修正。** 若目标是提高分类准确率，需要改变哪些观测影响类别；若目标是减少错误采信，需要学会辨别错误，不能只压低全部概率。这个判断来自以下本地证据，尚不是新方法有效的结论。

| 已观察的问题 | 直接证据 | 优先研究的改动 |
|---|---|---|
| 高置信错误减少可由普通收缩重现 | 三条记录完整方法高置信错误为 45/9/22，匹配先验与浓度的算术平均为 44/7/19。 | 保留该强对照；将先验读取与类别融合分开，不再以单阈值错误数证明预算机制。 |
| 逐体素收缩损害最大概率排序 | 第三条完整方法正确性 AUROC 为 0.49612；同一份证据去先验读取为 0.74478，类别不变。 | 先比较证据分布、固定全局平滑、地图端温度校准以及独立正确性评分。 |
| 质量权重可能强化错误观测 | 已分析椅子体素等权 chair−floor 边际为 +3.61123，实际预算加权为 −11.75521；table 的质量排序出现反向。 | 等权回退、点支持/质量/语义熵项的分别消融，再考虑低自由度学习权重。 |
| 时间间隔不能保证视角多样性 | 现行代码对不同源按时间间隔计入支持，没有按体素相对相机视角去冗余。 | 对近似相同视角先归一化，再跨视角融合；检验长时间停留是否主导地图。 |

来源：[10 月 28 日完整结果](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261028_123511_先验匹配与采信对比_y_o5pfq_/README.md)、[个案及质量诊断](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)、[源间隔实现](../../semantic_mapping/runtime/voxel_map.py:433)。最后一项是代码性质；其是否为当前主要误差来源仍需实验。

本轮用户进一步询问“分割精度是否更重要”。**若论文主目标是提高语义地图质量，应优先验证最终三维类别与逐类 IoU/mIoU，先纠正错误权重，再按证据检验视角均衡或几何关联；概率读取和可信筛选是并行代价或后续分支。** 这里不能把二维输入分割与三维地图评价混同，也不是规定所有不确定性论文必须以精度为主。官方任务定义及能改变类别的方法依据见[精度优先证据附录](SEMANTIC_MAP_ACCURACY_PRIMARY_EVIDENCE_20261028.md)。

推荐的有限目标为：**纠正错误权重；检验新视角/正确空间关联能否带来额外类别收益；在类别输出固定后恢复有用的可信排序。** 正温度、固定平滑和普通加权平均本身均为成熟方法，不能直接作为新的算法贡献。

## 2. 一手研究给出的可迁移依据

| 方法与来源 | 原研究支持什么 | 对本项目的迁移判断 |
|---|---|---|
| Marques 等，ICRA 2024，*On the Overconfidence Problem in Semantic 3D Mapping*，GLFS：[论文](https://motion.cs.illinois.edu/papers/ICRA2024_Marques_OverconfidenceSemanticMapping.pdf)、[预印本 V-B–V-D](https://arxiv.org/html/2311.10018v1)、[作者代码](https://github.com/joaomcm/Semantic-3D-Mapping-Uncertainty-Calibration) | 讨论相关观测、视角采样偏差；在最终地图层优化融合、温度和观测权重。二维校准不能自动保证地图校准。 | 最贴近当前问题。借鉴地图级优化目标及视角因素；先做少参数适配，不直接移植整套系统。GLFS 是该论文的方法名称。 |
| Guo 等，ICML 2017，*On Calibration of Modern Neural Networks*：[论文 §4.2](https://proceedings.mlr.press/v70/guo17a/guo17a.pdf) | 在验证集上按 NLL 拟合正温度；输出端温标保持预测类别。 | 作为所有融合方法共同享有的低成本概率基线，不能声称它本身提高最终分类准确率。 |
| Wang 等，CVPR 2023，*On Calibrating Semantic Segmentation Models: Analyses and an Algorithm*：[论文 §5.1、§6](https://arxiv.org/html/2212.12053v3)、[作者实现说明](https://github.com/dwang181/selectivecal) | 以预测概率训练正确/错误选择器，再对预测错误组施加不同温度；主要检验分割校准。 | 很契合“少压低正确预测”的目标。先将思想迁移到体素级小模型，并独立验证筛选风险；原论文的 ECE 改善不等于本项目 AURC 已改善。 |
| Corbière 等，NeurIPS 2019，*Addressing Failure Prediction by Learning Model Confidence*：[论文 §2](https://proceedings.neurips.cc/paper_files/paper/2019/file/757f843a169cc678064d9530d12a1881-Paper.pdf)、[ConfidNet 作者代码](https://github.com/valeoai/ConfidNet) | 用真类概率 TCP 作为监督目标学习失败识别，部署时预测 TCP，不能读取真实类别；原实现使用网络特征。 | 支持单独学习可信度，而非把 max probability 当作正确概率。我们的小型统计特征选择器是适配方案，不是完整复现 ConfidNet。 |
| Geifman、El-Yaniv，ICML 2019，*SelectiveNet*：[论文](https://proceedings.mlr.press/v97/geifman19a.html)、[作者代码](https://github.com/geifmany/selectivenet) | 联合学习预测与拒绝，直接考虑风险—覆盖取舍。 | 提供目标定义；当前不优先重训整个网络。先固定地图类别，比较相同采信量的风险。 |
| Kull 等，NeurIPS 2019，*Beyond temperature scaling … Dirichlet calibration*：[论文 §3，式 (7)](https://papers.neurips.cc/paper/9397-beyond-temperature-scaling-obtaining-well-calibrated-multi-class-probabilities-with-dirichlet-calibration.pdf)、[作者主页](https://dirichletcal.github.io/) | 对 log 概率施加正则化线性变换和 softmax，可修正类别相关偏差，也可能改变分类边界。 | 当 table/floor 等系统混淆有独立训练标签时可试；数据不足时先用温标或受约束向量变换，不能直接拟合高自由度矩阵。 |
| Kahl 等，ICLR 2024，*ValUES*：[正式论文入口](https://proceedings.iclr.cc/paper_files/paper/2024/hash/1548d98b62d3a4382a31ba77d89186cd-Abstract-Conference.html) | 分开检验校准、失败检测、分布外检测等用途，指出聚合方式的重要性。 | 不将一个总“置信度”在不同任务上的效果混为一谈；视角分歧也不能直接命名为已校准的认知不确定性。 |

这是面向现存失效机制的定向检索，不是所有语义地图方法的完整综述。Robust Fusion、BKI、ConvBKI 及其数据成本与局限见[附录](SEMANTIC_FUSION_PRIMARY_METHODS_20261028.md)。论文效果只适用于原研究设置，不能直接移作本系统的收益。

## 3. 第一步：把类别分布与证据强度分开

### 3.1 先修复比较方式，不靠更大的先验制造好看指标

记体素先验以上证据为 \(\mathbf E_v\)，总量 \(S_v=\sum_k E_{v,k}\)，证据分布 \(\mathbf m_v=\mathbf E_v/S_v\)。当前八类单位先验的读取为

\[
\mathbf p_v=(1-\lambda_v)\mathbf m_v+\lambda_v\mathbf u,
\quad \lambda_v=\frac8{8+S_v},\quad \mathbf u=\mathbf1/8.
\]

因此 `S_v` 既表示累积支持，又决定体素能否获得较高最大概率。不同体素的 \(\lambda_v\) 不同，可能让证据更充分但错误的体素排在正确体素之前。这是解析解释与现有排序实验一致的机制，**不等于已经证明 S 在所有情形都没有信息**。[实现](../../semantic_mapping/runtime/voxel_map.py:109)、[实测结果](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261028_123511_先验匹配与采信对比_y_o5pfq_/README.md)。

建议独立保存/评估三个量：类别分布 \(\mathbf m_v\)、支持描述 \((S_v,\text{有效源数},\text{视角组数})\)、采信分数 \(s_v\)。`S_v` 可以成为评分特征，但没有监督证据时不要强制将它解释为正确概率。零证据体素维持未知/未覆盖状态，单独报告，不能依靠均匀输出混入已观测结果。

### 3.2 一个必须保留的普通平滑基线

令所有体素共享同一个 \(0\leq\lambda<1\)：

\[
\widetilde{\mathbf p}_v=(1-\lambda)\mathbf m_v+\lambda\mathbf u.
\]

由代数直接得到：\(\arg\max\widetilde{\mathbf p}_v=\arg\max\mathbf m_v\)，且
\(\max\widetilde{\mathbf p}_v=(1-\lambda)\max\mathbf m_v+\lambda/8\)。因此相同采信比例下，按最大概率选出的体素及风险曲线保持不变，同分关系也保持。固定阈值采信数会变；NLL/Brier 则可能变好或变差。此为**本报告的解析推导与诊断基线**，不是新算法或实测收益。

另一个共同基线是地图输出温标：\(\widetilde{\mathbf p}_v=\operatorname{softmax}(\log\mathbf m_v/T)\)，\(T>0\)，数值零值用预先固定的小量处理。它保持最终类别；在多分类情形，不能笼统保证不同体素的 max-probability 排名不变。\(T\) 或 \(\lambda\) 仅在校准数据上按预定概率损失选择，测试冻结。[温标依据](https://proceedings.mlr.press/v70/guo17a/guo17a.pdf)。

两者的意义是找到“不过度牺牲排序的概率读取”。不能把找到最佳平滑强度写成质量预算已经有效。当前前两条记录去先验后 NLL 明显变差，故直接删除在线先验也没有充分依据。[既有结果](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261028_123511_先验匹配与采信对比_y_o5pfq_/README.md)。

## 4. 第二步：让融合权重有机会真正改对类别

### 4.1 先做等权与因子消融

以接纳后的帧—体素分布 \(\mathbf r_{vt}\) 为共享输入，独立比较每源等权、仅点支持、仅质量、原始点支持×质量×时间支持。先固定帧内质量加权，检验跨帧预算；随后另做帧内去掉语义熵因子的对照。原经典算术平均也用了同一质量加权帧内分布，不能把它描述为“完全无质量信息”。[预算和帧内聚合](../../semantic_mapping/runtime/voxel_map.py:319)、[经典比较协议](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261025_132217_经典融合对比_uc4r7ydy/config/protocol.json)。

当前语义权重 \(q_{sem}=0.15+0.85(1-H/\log8)\) 对低熵错误也给高权重。对存档参数与对应版本确认一致后，正的 \(q_{sem}\) 可由逐点 logits 重算，\(q/q_{sem}\) 可用于去掉这一项的对照，允许 float32 保存误差；不能由此声称已独立恢复所有运动/密度因子。改变 q 后要重新计算帧内聚合，并将“只改预算”和“同时改帧内分布”分开命名。[语义因子与乘积代码](../../semantic_mapping/runtime/reliability_factors.py:153)。

若学习质量，建议先用少量可解释特征拟合 \(h_\theta(z_{vt})\)，再以受约束权重与等权基线比较。一个**本项目候选形式**为

\[
w_{vt}=(1-\beta)+\beta h_\theta(z_{vt}),\quad
0\leq h_\theta\leq2,\quad 0\leq\beta<1,
\qquad
\mathbf m_v=\frac{\sum_t w_{vt}\mathbf r_{vt}}{\sum_t w_{vt}}.
\]

\(\beta=0\) 是明确的等权回退；有界权重限制单帧影响，但不保证性能。当前最终支持上限带来的历史缩放还会产生时间偏置，故上述归一化均值必须作为明确定义的新对照，不能冒充原 alpha 更新。是否保留现行点支持和时间因子要在各臂中写明。

训练目标不能仅是“输入 argmax 是否正确”：帧正确性与对最终融合的贡献不是同一个量。可以先用正确性监督形成可解释初始化，最终按分组验证的地图 NLL/分类结果选取低自由度权重；若它不能优于等权，保留等权。地图级学习目标借鉴 GLFS，本式并非 GLFS 原公式。[GLFS V-C/V-D](https://arxiv.org/html/2311.10018v1)。

### 4.2 更值得检验的结构改动：按视角组均衡融合

不同时间戳不等于不同信息。把同一体素相对于相机的射线方向、距离相近的观测归为组 \(g\)，先计算每组概率，再在组之间平均：

\[
\mathbf r_{vg}=\frac{\sum_{t\in g}w_{vt}\mathbf r_{vt}}{\sum_{t\in g}w_{vt}},
\qquad
\mathbf m_v=\frac{\sum_g\omega_{vg}\mathbf r_{vg}}{\sum_g\omega_{vg}}.
\]

**首个版本固定 \(w_{vt}=1,\ \omega_{vg}=1\)**，只检验视角均衡，不同时学习质量、引入遗忘或改先验。每个有效组具有同等总影响，停留更久主要精化该组均值；不会仅因该视角多拍几十帧而不断扩大组权重。该设计是对文献视角密度问题的本项目适配，不是原论文完整方法。[GLFS §IV/V-B](https://arxiv.org/html/2311.10018v1)。

例如一个错误角度观测 50 次、另一个正确角度观测 10 次，普通帧平均按 50:10 分配影响，组平均先使两角度各占一组；最终类别仍由两组完整概率决定，不能只凭组数保证改对。组内新增帧可能改变组均值，因此“重复不增权”不等于概率完全不变化。

在线实现需要保存各组累计量，更新该组后重新汇总；不能把每次的新组均值反复加进全局 alpha，否则又累计了重复支持。固定几何分组边界应在开发阶段确定，报告邻近边界敏感性和内存开销。组数只是多样性代理，不能直接称为独立样本数；同一模型的系统错误可能跨多个角度保持一致。

这条路线可能提高分类结果，也可能丢掉某些确实有用的重复观测。必须同时检验错误视角长停留、正确视角长停留、返回正确视角后的恢复；不能只展示一种有利轨迹。若等权视角组仍不能帮助 table，继续叠加去冗余不是充分解决方案。

## 5. 第三步：直接学习“这次地图预测是否可信”

### 5.1 固定类别，先比较选择器

针对“相同采信比例下少选错误”，可在独立标注数据上拟合

\[
s_v=g_\phi(z_v)\approx P(\widehat y_v=y_v\mid z_v).
\]

首版用正则化逻辑回归等小模型，特征先限于完整八类证据概率或 top-2 边际、熵、支持量、视角组数、组间分歧；位置坐标和手工实验阶段名不作为学习捷径。预测类别可作为特征，真实类别只能构造训练目标。标签按物体/采集分组，训练与检验分开。此为受 ConfidNet 与 Selective Scaling 启发的轻量适配，不是它们的原架构。[ConfidNet §2](https://proceedings.neurips.cc/paper_files/paper/2019/file/757f843a169cc678064d9530d12a1881-Paper.pdf)、[Selective Scaling §5.1/§6](https://arxiv.org/html/2212.12053v3)。

可以计算组间分歧 \(D_v=H(\sum_g a_g\mathbf r_{vg})-\sum_g a_gH(\mathbf r_{vg})\)，其中 \(a_g\geq0,\sum_g a_g=1\)。这是分布分歧特征，不是自动成立的“认知不确定性”；所有视角一致错误时 D 也可能很低。此定义与解释为本项目候选特征；不声称它单独识别高置信错误。

先在**同一套固定类别输出**上比较 max probability、负熵、top-2 边际、现行 `get_confidence()`、新选择器，避免类别变化混入排序收益。既有 10 月 28 日实验只评估 max probability，尚未评估 `get_confidence()`；该函数可从已存 alpha 和参数复算。[代码](../../semantic_mapping/runtime/voxel_map.py:140)。

### 5.2 选择性温标：尽量保留正确预测的高置信

若选择器确有外部验证的辨别力，再借鉴 Selective Scaling，令“较可信”和“较不可信”组分别使用正温度：

\[
T_v=\begin{cases}T_{good},&s_v\geq\tau,\\T_{risk},&s_v<\tau,\end{cases}
\qquad
\widetilde{\mathbf p}_v=\operatorname{softmax}(\log\mathbf m_v/T_v).
\]

\(T_{good},T_{risk},\tau\) 必须在开发/校准分组上选择；不要照搬极大温度或假定 `T_good=1` 在本数据最优。正温度作用于**最终地图输出**时不改类别，但会改变体素间排序。放在帧融合之前则可能改变最终地图类别，这两种实验需要分开。[原论文 §5.1](https://arxiv.org/html/2212.12053v3)、[作者实现说明](https://github.com/dwang181/selectivecal)。

验收不能仅看 ECE 或错误数降低：必须同时报告 NLL、Brier、固定采信量风险以及高置信正确预测保留数。若选择器将很多正确预测误分到风险组，会再次出现本轮的过度保守。若只有风险排序变好，结论只写“更适合筛选/复查”，不能写最终地图精度提高；相应目标区别见 [SelectiveNet](https://proceedings.mlr.press/v97/geifman19a.html) 与 [ValUES](https://proceedings.iclr.cc/paper_files/paper/2024/hash/1548d98b62d3a4382a31ba77d89186cd-Abstract-Conference.html)。

## 6. 条件成立后再推进的方法

**类别相关校准。** \(\widetilde{\mathbf p}=\operatorname{softmax}(W\log\mathbf m+b)\) 可以改变类别，适合检查稳定的类别偏差，但本地只有少数参考类别，不能直接拟合不受约束的 8×8 变换。先比较标量温度和受正则约束的对角变换；缺乏参考覆盖的类需要补标签或限制其参数。它叫 Dirichlet calibration 是其推导来源，并不意味着给现有 Dirichlet 先验增加计数。[原式与正则化依据](https://papers.neurips.cc/paper/9397-beyond-temperature-scaling-obtaining-well-calibrated-multi-class-probabilities-with-dirichlet-calibration.pdf)。

**几何可见性与边界过滤。** 如果检查发现后景点投影到前景物体、薄物体边缘概率混合，先修正关联。现存相机深度/像素关联可做稀疏深度缓冲的候选实验，但稀疏点云不是完整相机深度，保留点不等于已经证明可见。禁止把评估用的 Gazebo 真值几何直接送给融合权重，否则评估标签与算法输入混用。该建议是针对[现行投影路径](../../semantic_mapping/runtime/semantic_projection.py)的工程假设，尚未确认为失效根因。

**空间传播与多模型不确定性。** BKI/ConvBKI 可研究邻近空间支持；Robust Fusion 使用模型不确定性及稳健融合。但空间传播可能扩散错误，MC dropout/集成需要额外推理，现存单次后验不包含这种方差。详见[来源和成本附录](SEMANTIC_FUSION_PRIMARY_METHODS_20261028.md)。它们不是本轮首个改动。

**条件遗忘暂后置。** 当前已分析椅子体素未达证据上限，问题首先是加权边际翻转；因此先修正输入/权重，再决定是否需要可靠新视角驱动的历史回退。静态场景没有新观察时自动遗忘，不会增加正确语义信息。[本地个案证据](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)。

## 7. 现有数据到底支持哪些工作

本轮实际读取三条 `fusion_trace/events.jsonl`，检查了每个 observation 的 NPZ 字段目录；没有重跑分割或融合。全部 trace 分别有 179/207/317 次 observation；先前固定比较窗口内回放 174/197/224 帧，合计 595，二者不是同一计数范围。三条 trace 的全部 observation 都保留以下几何字段：`sensor_points`、`pixel_u/v`、`camera_depth`、`camera_matrix`、`lidar_to_camera`、`source_to_map`；并有逐点 `logits`、`reliability` 和源时间戳。字段存在性检查不替代几何精度验证。[写入实现](../../semantic_mapping/runtime/fusion_trace.py)、[源路径清单](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261025_132217_经典融合对比_uc4r7ydy/config/protocol.json)。

| 工作 | 当前可行程度 | 必须保留的边界 |
|---|---|---|
| 固定平滑、地图温标、现行置信分数对照 | 已存最终分布、alpha 足够。 | 拟合可以在旧数据做开发探索，不能当新独立检验。 |
| 等权/质量/点数/语义因子消融 | 逐点 logits 与 q、帧源信息足够开展。 | 原模型和类别映射固定；因子重建需对照存档参数及原公式。 |
| 相对视角分组 | 可计算 \(T_{map\leftarrow camera}=T_{map\leftarrow source}(T_{camera\leftarrow source})^{-1}\)，得到相机原点后计算体素射线和距离。 | `source_to_map` 是原在线点云时刻变换，不是新增的图像采集时刻精确位姿；保留原时间偏差，不凭此宣称消除了同步误差。 |
| 基于概率/几何统计的小选择器 | 可构造探索性特征与局部几何参考标签。 | 独立物体/场景标签和划分仍不足，三条同世界记录不能支持正式泛化。 |
| 深度缓冲候选过滤 | 已投影点深度与像素可用。 | 缺少完整稠密可见性，需同时报告丢点及空间覆盖损失。 |
| 重训/完整复现特征型 ConfidNet、MC dropout | 不能仅靠现存逐点后验完成。 | 唯一保存 RGB 与稠密后验分别仅 36/42/64 份；其余需核对原 bag 再恢复图像或重推理，不假设数据齐全。 |

当前可先完成“是否值得继续”的开发实验；独立泛化仍需新物体、视角或场景数据。领域偏移会改变可靠性，单一校准集效果不可泛化保证，相关实证见 [Ovadia 等，NeurIPS 2019](https://proceedings.neurips.cc/paper/2019/hash/8558cb408c1d76621371888657d2eb1d-Abstract.html)。

## 8. 最小实验与决策规则

以下按功能编号，均为待执行协议建议，不是已产生的新实验。若以分类/IoU 为主，优先 B，再按归因选择 C 或 E；A 的等先验/校准强对照始终保留，但不要求先开发新校准器再修正类别。D 在类别固定后单独验证，避免以更少回答替代更准确的地图。

| 阶段 | 必须保留的对照 | 主要问题与继续条件 |
|---|---|---|
| A：读取与评分 | 完整方法、算术平均、先验浓度匹配平均、同一证据去先验；增加固定全局平滑、温标与现行 `get_confidence()`。 | 能否改善概率损失同时保住排序？固定 λ 风险曲线应解析不变，用作实现核对。仅阈值错误减少不算额外机制收益。 |
| B：权重归因 | 相同帧分布与源接纳下，每源等权、仅质量、仅点支持、原预算；语义熵因子另拆。 | 是否有明确权重因素使正确/错误边际反向？没有支持的因子不继续增大权重。 |
| C：视角均衡 | 普通帧平均、等权视角组平均；再与通过 B 的权重结合。 | 类别/mIoU 或恢复是否改善，正确视角停留是否付出代价？结果若只是降低 max probability，不能归因于更正确的融合。 |
| D：可信筛选 | 固定同一地图类别，比较 max probability、负熵、边际、当前置信分数、轻量选择器；有收益后再加选择性温标。 | 相同 50/60/80/90% 采信量风险更低，正确预测保留更多；报告全曲线，不只挑有利点。 |
| E：系统性混淆/几何关联 | 受约束类别校准或可见性过滤，一次一个改动。 | 有独立标签或几何归因证据再做；同时报告类别变化、未覆盖体素及运行成本。 |

所有新增融合方法至少享有同等的校准机会；既比较原始输出，也比较独立校准后的输出。参考标签、评估体素集合和主窗口固定，未覆盖计数不能消失。过滤方法除共同覆盖比较外，还报告固定全参考域的结果和空间覆盖，避免通过少回答提高分数。

旧三条记录已反复用于设计，留一记录交叉验证也只能算探索；同一房间同一物体仍可能泄漏。正式评估分离训练、校准/选择、测试，按物体/采集或场景划分，不能随机拆相邻帧或同一体素；同体素多个时间前缀必须处于同一分组。实验标签不进入在线特征，选择器不能用最终真类概率作测试输入。

准确性报告正确数、逐类 IoU/混淆、预定类别 mIoU；概率报告 NLL、Brier、可靠性图；采信报告相同覆盖率风险、AURC、正确性 AUROC，以及阈值 0.5/0.7/0.9 下选中正确/错误数和全部分母。比较选择器时固定类别；比较不同融合时，解释 AURC 同时受基础错误率影响。统计汇总单位为采集/物体块，而非把大量相关体素当独立重复。[既有指标实现](../../semantic_mapping/offline/compare_prior_selection.py)、[用途分离依据](https://proceedings.iclr.cc/paper_files/paper/2024/hash/1548d98b62d3a4382a31ba77d89186cd-Abstract-Conference.html)。

## 9. 论文层面的可主张范围

如果视角均衡或修正权重在独立测试改善分类，且收益不能由等权与相同校准解释，可研究“相关观测条件下的有效支持分配”。如果只改善固定采信量风险，可研究“面向语义地图的预测选择/复查依据”。如果仅改善 NLL/Brier，则主张概率表达改善，仍要区分校准与分辨能力。它们需要不同证据，不要求每个指标全部领先，但不能以一个有利指标代替原目标。

当前材料已经否定了部分强解释，并未否定整个研究方向。**最值得争取的是：让不同视角的可靠证据真正改变类别，同时保留对可信预测的分辨力。** “先验更强”“熵更低”“保存了更多次数”不能单独构成这种证明。论文新颖性还需与 GLFS、视角加权及选择性校准明确区分；本调研不保证录用或预设性能提升。

本次只新增调研与数据可行性核对，更新研究入口；未修改运行算法、配置或实验记录，未训练、重采集、启动 ROS/Gazebo、操作硬件、提交或推送。开始工作时分支 `main`，HEAD `d3270870c5ad8b0e5179cab87bb9e4ae16abb6f6`；现有未提交修改均保留。

## 10. 本轮补充：以三维分类收益为主时，先验证可纠正性

### 10.1 三层评价的主次

**官方事实与本项目判断要分开。** ScanNet 将二维逐像素分割和三维逐 mesh vertex 标签分别评价；不能用漂亮的二维 mask 证明三维融合提高。对本项目当前的地图改进目标，建议以固定三维参考域、预定类别集的 mIoU 为主要终点，并完整报告逐类 IoU、precision/recall、混淆、总体正确数和空间覆盖。尤其保留 table/floor 等混淆，不能仅凭面积较大的 floor/wall 提高总体正确率就认定家具地图改善。相关官方脚本与原论文证据见[精度附录](SEMANTIC_MAP_ACCURACY_PRIMARY_EVIDENCE_20261028.md)。

NLL/Brier、可靠性图和采信风险分别检查概率表达、校准与排序代价。若本文改为研究预测拒绝/复查，风险—覆盖才可成为主要终点；这需要明确新的研究问题和相应独立证据，不应因当前准确率未领先而事后换主指标。[SelectiveNet 原论文](https://proceedings.mlr.press/v97/geifman19a.html)、[ConfidNet §2.1–2.2](https://proceedings.neurips.cc/paper_files/paper/2019/file/757f843a169cc678064d9530d12a1881-Paper.pdf)

当前记录 1/2/3 的参考只包含三或四类，原代码平均的是各记录参考出现类别。新实验要预先固定类别集合与缺类处理，记录各类样本和排除量；不能直接用不同类别构成的两条记录 mIoU 判断场景变好。若更换或微调 SegFormer，要分开报告前端提升与同一前端下的融合差值。现有范围不足以宣称官方 ScanNet++ 指标或全场景八类成绩。[当前指标实现](../../semantic_mapping/offline/compare_classical_fusion.py:85)、[官方 ScanNet++ 评价入口](https://github.com/scannetpp/scannetpp/blob/main/semantic/eval/eval_semantic.py)

### 10.2 先判断现有软输入能否把类别改对

以下是**由非负加权融合直接推导的本项目诊断提案**，不是引用文献的新算法，也尚未执行。对一个固定体素，取所有被接纳的帧内分布 \(\mathbf r_t\) 和离线参考真类 \(y\)。可求解：

\[
\max_{\mathbf w,\delta}\ \delta,
\qquad
\sum_t w_t(r_{t,y}-r_{t,c})\ge\delta\quad \forall c\ne y,
\qquad
w_t\ge0,\quad\sum_t w_t=1.
\]

若最优 \(\delta>0\)，说明存在某种非负加权能让真类严格超过所有竞争类，现有输入至少有可供选择的类别信息；不代表部署时能找出该权重。若 \(\delta\le0\)，在固定这些输入、类别无关非负权重与对称先验的范围内，不能获得严格正确优势，应检查前端混淆、错误投影或引入新视角/空间支持，而不是继续试同一类权重。零边际还可能涉及并列 argmax，不应说成绝对不可能正确。

该 oracle 只用于离线判断方向和分析潜在上限，参考类别不能进入在线权重，也不能将 oracle 数值写为可部署算法精度。仅检查“是否有一帧 argmax 正确”还不够：例如真实类 A 的两帧分布为 `(0.4,0.6,0)` 和 `(0.4,0,0.6)`，各帧都错，平均却得到 `(0.4,0.3,0.3)` 而正确。上述联合边际条件比逐帧正确数更准确；其数学基础是[当前软概率加性聚合](../../semantic_mapping/runtime/voxel_map.py:383)。

### 10.3 第一轮类别改进的具体、有限对照

在相同接纳源和帧内分布下，先比较每源等权、仅时间支持 \(s\)、\(s\min(N,3)\)、\(s\bar q\)、当前 \(s\min(N,3)\bar q\)。保留独立的时间对照，避免把时间变化算成点数或质量收益。第一层可先用未截断的归一化软支持检查相对权重是否翻转边际；与当前有总量限幅的运行规则做兼容回放时，另行说明历史缩放带来的时间影响，不能混为同一实验。[原预算与间隔实现](../../semantic_mapping/runtime/voxel_map.py:319)、[时间融合适配依据 GLFS §V-A/B](https://arxiv.org/html/2311.10018v1#S5.SS2)

如果语义熵项是问题，再分别做“只去该预算折扣”和“连帧内分布一并重算”的单因素比较；不能把两个改动同时加入后声称已归因。若单纯修正权重不足而有多视角正确支持，继续 §4.2 的等权视角组平均：先检验不同视角支持，而非同时学习所有权重。几何遮挡应在错误关联证据出现后优先修正，局部孤立噪声再考虑边界受控空间核；跨视角一致的系统性错误不会因为扩大邻域而自动消失。[可见性原文 §III-D1](https://arxiv.org/html/2007.05490v1#S3.SS4.SSS1)、[ConvBKI §IV/VI](https://arxiv.org/html/2310.16020v3#S4)

当前最值得先执行的是预算因子的上述对照，而不是调更大的先验、直接训练高自由度校准器，或一次加入视角、空间核与遗忘。三条现有记录只能用于开发与否定不合适机制；选定方案后仍需在未用于设计的数据上验证。以上优先级是依据本地失败证据与一手机制作出的研究判断，尚无新收益实测。
