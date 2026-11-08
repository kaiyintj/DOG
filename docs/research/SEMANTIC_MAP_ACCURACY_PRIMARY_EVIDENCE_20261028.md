# 以地图类别正确性为主：评价口径与算法改进的一手证据

核对日期：2026-10-28（Asia/Taipei）。本文补充[综合改进方案](SEMANTIC_FUSION_IMPROVEMENT_PLAN_20261028.md)和[一手方法附录](SEMANTIC_FUSION_PRIMARY_METHODS_20261028.md)，专门回答“分割精度是否更重要”和“哪些机制能真正改类别”。只核查原论文、官方 benchmark 与作者代码；没有新增算法实现、性能实验、训练或数据下载。

编辑前已读取本仓库 `AGENTS.md`，记录分支 `main`、HEAD `d3270870c5ad8b0e5179cab87bb9e4ae16abb6f6` 及已有未提交修改；本文不改动它们。

## 1. 评价对象首先要说清：2D 输入分割与 3D 地图标签不同

**官方事实 S1 — ScanNet 将两种任务分开。** 2D semantic label 评价图像逐像素标签；3D semantic label 评价三维扫描网格逐顶点标签，网格/点/体素等其他表示的预测需对应到参考 mesh vertices。两者都用 IoU 排序，但评价样本不是同一对象。来源：[ScanNet 官方 2D 任务的 Evaluation and metrics](https://kaldir.vc.in.tum.de/scannet_benchmark/semantic_label_2d)、[官方 3D 任务的 Evaluation and metrics](https://kaldir.vc.in.tum.de/scannet_benchmark/semantic_label_3d)。3D 官方脚本也独立构造混淆矩阵、逐类 IoU，并忽略预先声明的无效参考类：[作者 evaluate_semantic_label.py](https://github.com/ScanNet/ScanNet/blob/master/BenchmarkScripts/3d_evaluation/evaluate_semantic_label.py)。

**官方事实 S2 — ScanNet++ 有自己的标签与匹配约定。** 官方工具 `eval_semantic()` 以每个 scene 的顶点数核对预测与参考，默认构造 Top-1、Top-3 两种评价；`ConfMat` 支持多个有效真值标签，`per_class_iu()` 按混淆矩阵计算 IoU，`miou` 是逐类 IoU 的 `nanmean`。来源：[官方评估入口](https://github.com/scannetpp/scannetpp/blob/main/semantic/eval/eval_semantic.py)、[官方混淆矩阵与多标签处理](https://github.com/scannetpp/scannetpp/blob/main/semantic/utils/confmat.py)、[官方文档 Toolbox/语义任务数据说明](https://scannetpp.mlsg.cit.tum.de/scannetpp/documentation)。

**对本项目的判断（推断）。** 若目标是改善 GA-BSVM 的语义地图类别，主要终点应落在最终三维输出的正确性：预先固定评价域与类别集的逐类 IoU/mIoU，辅以总体正确率、precision/recall、混淆矩阵和覆盖量。输入 SegFormer 未改时，不能用单张二维分割图的好坏代替三维融合收益；二维评测仍可用于诊断错误首先来自模型、类别映射还是三维关联。当前 Small House 局部参考 mIoU 不能命名为官方 ScanNet/ScanNet++ mIoU，迁移公共数据时必须另行匹配其参考位置、类别映射、忽略标签及多标签约定。[本地公式与当前参考范围](GA_BSVM_FORMULAS_AND_METHOD_COMPARISON_20261026.md)

在固定参考中，

\[
\mathrm{IoU}_c=\frac{TP_c}{TP_c+FP_c+FN_c},\qquad
\mathrm{mIoU}=\frac{1}{|\mathcal C|}\sum_{c\in\mathcal C}\mathrm{IoU}_c.
\]

这里的类别集 \(\mathcal C\) 应事前规定，而不是只留下改进的类别。总体正确率会受表面面积/类别频率影响；mIoU 对预定类别取等权平均，但也不能单独告诉读者小实例和边界的表现。因而不能只拿正确体素总数作唯一主要结果，也不能在方法过滤掉难点后只评它仍愿意回答的部分。这是根据指标定义和本地覆盖限制作出的评价设计判断，而非官方对本项目论文的录用要求。

**主次取决于论文问题。** 以“地图类别更准确”为目标时，以上分类指标是主结果，NLL/Brier、校准及风险—覆盖是辅助性质与代价；以“固定类别下更少错误采信”为目标时，风险—覆盖可以是主结果。两者不互相替代，也不存在所有语义建图论文都必须使用相同主指标的规定。

## 2. SemanticFusion：融合可以改类别，但空间平滑不是免费收益

**原文事实 S3。** SemanticFusion 在 III-C 递归融合 surfel 类别概率，在 III-D 用位置、颜色和法向的 CRF 正则；IV-D/Table I 比较同一单帧网络和融合后的分割，IV-E 也评估三维地图投影回图像后的分割。作者明确记录：频繁 CRF 会压过新预测；其表中 CRF 并非对每种前端都提高精度，且纯旋转轨迹的多视点收益较小。[原文 III-C/D、IV-C/E 与 Table I](https://arxiv.org/html/1609.05130v2)

**对本项目的适配判断。** 不应将该论文简化成“只要邻域平滑就能纠错”。多视角分布给竞争类别增加不同相对支持，CRF 又改变类别相关的邻域项，因此两者确有改变 argmax 的机制；但若邻域内共同带有同一系统错误，空间项也可能传播错误。当前先检验等权/预算及不同视角的信息，再考虑有边界约束的邻域项更可解释。原文存在投影二维评价，亦说明“所有语义地图论文必须只评 3D mIoU”是过强概括；评价对象和覆盖补全规则需显式写明。

## 3. ConvBKI：改变类别相关的空间支持，而非只收缩概率

**原文事实 S4。** ConvBKI 的 IV-A 式 (12)–(16) 把软语义分布按空间核累加到体素，用逐类卷积实现并学习不同类别的核尺度；IV-B 以最终语义似然训练，VI 采用 weighted negative log-likelihood。VI-A 的概率建图比较按 IoU 评价。VI-C 显示空间核大小与计算代价相关，并明确讨论：平滑能缓解一定的随机噪声，但大量噪声及跨视角持续的系统性错误仍是限制。[原文 IV-A/B、VI-A/C](https://arxiv.org/html/2310.16020v3)

**可用实现事实。** 作者的 `NeuralBKI` 仓库是早期 ICRA 2023 代码，README 指向带滑动局部地图的 T-RO 2024 扩展 `BKI_ROS`；不是本项目已安装或已运行的代码。[作者 NeuralBKI 说明](https://github.com/UMich-CURLY/NeuralBKI)、[作者 BKI_ROS](https://github.com/UMich-CURLY/BKI_ROS)

**对本项目的适配判断。** 一个低成本起点是先试固定、局部的空间证据聚合，再在有足够独立标注和类别覆盖时考虑逐类少参数核；不需要立刻替换整套网络。它能改类别的原因是给目标体素带入不同空间观测且类别项的相对总支持发生变化。若每类都乘同一个正数，或只给每类加相同先验，就没有这种类别排序变化。现有位置信息支持位置核开发对照，但“保护边界”的核还需要可用深度/颜色/法向及对应核验，不能仅用位置核就这样命名。

训练 NLL 与评价 mIoU 并不冲突：前者是可优化的概率损失，后者检验最终分类结果；原文使用 NLL 不等于本地 NLL 降低就必然提升 mIoU。当前资料不足以保证完整 ConvBKI 比现有均值更好；它也不直接解决已经观察到的低熵错误被赋大权重的问题。

## 4. 当前研究应怎样按“分类收益”重新排序

以下均是结合本地[先验对照](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)和上述机制的方案推断，不是新增实验结论：

1. **先纠正相对支持，再调输出读取。** 优先做固定输入下的等权、点支持、质量、语义熵项消融，寻找是否把正确类优势加权反转。概率收缩和采信分数可并行诊断，但不能作为类别改善的替代目标。
2. **针对输入错误类型选择结构。** 视角重复偏置可用按几何视角均衡的对照检验；投影错误需要先看可见性证据；局部孤立噪声再考虑空间核。已有综合方案中三种路线的具体表达与失败方式直接引用，不在此复制。
3. **原图前端与地图收益分开。** 先保持前端/语义映射/输入记录相同比较融合；若重新训练或换更强分割模型，则单独报告前端变化，并做同一前端下的融合差值，不能把它全部算给地图更新。
4. **接受小而真实的类别增益，不预设百分比门槛。** 要看预定类别、覆盖和独立记录上是否可重复、代价是否解释清楚；仅增加 1 个体素或只靠删除难区域，不能自动构成稳健贡献。现有三条记录已用于开发，不是新的独立测试。

与既有方案的关系：本附录没有发现其核心论文归属或公式对照必须撤回的事实错误；需要澄清的是优先级随论文主目标变化。若用户确认主目标是分类/IoU，应把“改变证据方向的权重与几何/视角结构”放在校准选择器之前，而不是先追求较低的高置信错误计数。

## 5. 本次核查范围

这里只做来源、机制和评价口径核查，既有三条结果与方案文件均未改动。新增文档的本地引用和空白已检查；未运行性能实验、构建、模型推理、ROS/Gazebo 或硬件。算法是否优于等权均值仍待开发实验和冻结后的独立验证。
