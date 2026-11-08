# 质量感知的有界证据概率语义建图：方法草稿与仿真验证缺口

核对日期：2026-10-24（Asia/Taipei）。范围：用户图片中的**创新点一**及其现有代码与仿真证据；不扩展到创新点二的目标确认和导航闭环。

本稿以中文学术论文正文为主，范围为图片中的创新点一，投稿期刊未指定。算法描述对应当前实现，连续观测和新增消融按待执行方案起草；未将计划写成已完成结果。下列中文正文可独立用于论文“实验内容与方法”章节，验证状态说明置于正文之后。

## 实验内容与方法

### 1. 实验平台与参数设置

本研究以静态室内环境中的概率语义建图为研究对象，实验平台采用 Gazebo Small House 场景与四足机器人仿真模型。系统输入包括 RGB 图像、LiDAR 点云及 IMU 数据，通过 FAST-LIO 获得里程计位姿，并利用 ADE20K 预训练的 SegFormer-B0 提取图像语义信息。模型输出按地板、墙面、门、椅子、桌子、置物架、床及未知类别聚合为八通道后验概率，并保留完整类别分布用于三维融合。RGB 图像与语义后验共享源图像标识，点云依据采集时刻的坐标变换映射至里程计坐标系。上述感知与定位组件分别参考 [FAST-LIO2](https://arxiv.org/abs/2107.06829) 与 [SegFormer](https://arxiv.org/abs/2105.15203)。

语义地图采用边长为 0.10 m 的体素，每个类别的 Dirichlet 先验参数设为 1，单次观测的点支持上限设为 3，总浓度上限设为 200。静态场景下不因目标暂时不可见而衰减历史证据或按观测年龄删除体素，地图范围与容量分别限制为机器人周围 30 m 和 250000 个体素。新采集数据使用量程初始化修复后的 LiDAR 仿真插件，不施加额外径向补偿。模型、传感器参数、融合参数与数据预处理在同一记录内的各方法之间保持一致。

### 2. 质量感知的有界证据融合方法

为区分观测可信程度与点云提供的几何支持，为投影有效点构建质量权重。运动质量由 0.15 s IMU 窗口内的角速度均方根和加速度模长相对重力的偏差确定；局部密度质量由半径 0.30 m 内的邻点数量确定；距离质量随传感器测距增加而衰减；语义质量依据类别后验的归一化熵计算。各项相乘得到点质量权重 rᵢ。当前室内配置将图像位置惩罚系数设为零，因此该项保持恒定。质量权重作为调节融合强度的代理量使用。

设第 t 次观测在体素 v 内包含 N(v, t) 个具有有效质量权重的点，其类别分布为 pᵢ。帧内融合分布与平均观测质量分别定义为

**p̄(v, t) = (∑ᵢ rᵢ × pᵢ) / (∑ᵢ rᵢ)**　（1）

**q̄(v, t) = (∑ᵢ rᵢ) / N(v, t)**　（2）

质量权重截取至 [0, 1]，零权重点保留在平均质量的分母中；当总权重为零时，不执行该体素更新。单次观测的证据预算定义为

**e(v, t) = min[N(v, t), B] × q̄(v, t)，B = 3**　（3）

该定义先限制点支持，再根据观测质量调整注入强度，使超过支持上限的同质量点不再增加证据预算。每个体素按相机身份及源图像时间戳记录已接纳观测，拒绝相同源图像的重复贡献，同时允许该图像向首次覆盖的体素提供证据。每个体素、每个相机保留最多 32 项近期源记录，并通过淘汰时间水位限制更早来源的再次接纳。

对首次接纳的源赋予单位时间支持；存在源历史时，采用新源与最近保留源之间的时间间隔 Δt，按 **s(Δt) = min[Δt / (0.10 s), 1]** 归一化支持量。长时间无观测不产生额外证据。结合源接纳与时间归一化后得到有效贡献 e有效(v, t)，并更新

**α̃(v, t) = α(v, t − 1) + e有效(v, t) × p̄(v, t)**　（4）

当总浓度超过上限时，仅对先验以上的累积证据进行比例缩放，保留单位先验。八类别设置下，浓度上限 200 对应先验以上最多 192 单位证据。体素类别概率取 **πₖ(v) = αₖ(v) / ∑ⱼ αⱼ(v)**，预测类别取最大概率对应类别。

### 3. 对照方法与消融设计

实验采用相同输入的配对回放设计。各方法共享点坐标、完整类别分布、质量权重、源图像身份、采集时间及地图剪枝事件，并从相同观测窗口起点的空地图开始融合。主要比较将所提预算 **e = min(N, B) × q̄** 替换为 **e = min(N × q̄, B)**，其余先验、源接纳规则、时间归一化及浓度上限保持一致，以检验质量加权与点支持限幅顺序的影响。

为进一步分离各机制的贡献，实验设置仅取消预算质量折扣、移除源身份限制和取消观测间隔限幅三类消融。其中，仅取消预算质量折扣时采用 **e = min(N, B)**，仍保留相同的质量加权帧内类别分布，用于识别质量对证据注入强度的独立作用。不同源帧等权平均与按平均质量加权的帧平均作为补充基线；两类平均法沿用相同帧内分布，其概率计算及总浓度处理差异单独说明。

质量因素的逐项消融与预算消融分别分析。逐项消融需从原始记录重新计算相应质量及帧内分布；预算消融保持帧内分布不变。结果按 N ≤ 3 与 N > 3 分层，并使用预先设定的质量区间报告各层样本量和方法差异。

### 4. 连续观测实验与受控机制实验

连续观测实验包括持续参考视角观察和视角扰动两类条件。参考位姿、扰动位姿及目标实例通过独立预试验确定，并在方法比较前固定。视角扰动条件依次包括 30 s 参考观察、20 s 不利视角观察和返回参考位姿后的 90 s 恢复观察；参考条件在对应阶段保持原位。时长均采用仿真时间，位姿转换过程完整保留并单独标记，每次转换最多允许 60 s。初步重复性实验为每种条件设置三次独立初始化录制，按两类条件交错的固定顺序执行，用于检验流程可行性并估计采集间变异。正式效果比较的重复次数依据预实验变异和预先指定的最小有意义差异确定。

同源限制通过将同一已记录观测重复输入 1、3 和 10 次进行检验，分别考察正确地图受到错误输入污染及错误地图接受正确输入后的变化。空窗限制通过设置 0.2、5、30 和 60 s 的观测间隔，比较相同当前观测的有效注入量与后验变化。点支持敏感性采用固定随机种子保留同一真实帧中 25%、50% 和 100% 的点。固定原质量权重的抽样用于检验融合层预算响应；重新估计密度及质量的抽样用于检验完整质量机制，两者分别报告。人工重复、时间重排及点抽样均属于受控回放，不计为新的独立采集。

### 5. 独立参考标签与评价区域

参考标签由仿真场景的视觉表面、碰撞表面、记录射线与真实位姿构建，标签生成不读取语义模型预测。当端点对应的视觉与碰撞表面类别一致、表面距离不超过 0.03 m，且与竞争类别的距离差至少为 0.02 m 时，接纳该端点类别。一个评价体素内的全部关联端点须解析为同一类别；未解析、混合类别和跨评价区域边界的体素予以排除，并分别报告数量。

评价区域与排除规则在方法比较前固定，并通过代表性 RGB 图像核验投影对应关系。标签敏感性分别在表面距离不超过 0.01、0.02 和 0.03 m 的子集中计算。参考范围限定为满足关联条件的局部表面。移动段的几何关联误差另行检查；无法可靠确定端点类别的移动段不纳入主要语义精度评价，转场和停稳窗口分别报告。

### 6. 评价指标与统计分析

以进入不利视角转场前、两方法共同正确且参考有效的体素构成配对初始集合，分别统计扰动期间曾发生类别错误及返回转场开始前仍错误的比例。覆盖丢失单独报告，同时给出各方法全部评价区域的覆盖率与正确数量，以识别错误污染和地图覆盖变化。

恢复评价以返回参考位姿并停稳前的地图状态为初始状态，同时分析全部初始错误与两方法共同初始错误集合。当连续六个不同源图像产生正有效贡献，且每次更新后的地图类别均与参考一致时，定义为稳定恢复。记录首次稳定恢复所需的仿真时间和新源数量，并区分曾经稳定、结束时仍稳定及恢复后再次出错。未再次观测、有效新源不足、未获得正确输入和未恢复的体素均保留；仅针对恢复者计算的时间统计同时给出对应分母。

语义准确性采用逐类准确率及限定参考域内的交并比评价；概率预测采用负对数似然（NLL）与多类别 Brier 分数评价。最大类别概率不低于 0.7 且预测错误的体素定义为高置信错误，分别报告其占全部覆盖体素及全部错误体素的比例。质量分数的判别能力通过正确、错误输入的分布及 AUROC 评价；缺少正样本或负样本的类别不计算 AUROC。

统计以一次初始化录制的数据包为重复单位，首先计算每次采集内的方法配对差值，再分别汇总各观测条件下的均值与标准差。体素、帧及同一记录产生的压力设置不作为独立重复。全部采集尝试、失败案例与无覆盖情况均纳入记录。计算成本分别报告融合处理时间、端到端延迟和内存占用。

## 补充验证是否需要新做实验

需要区分新增离线比较与重新启动 Gazebo 采集数据。**需要新增一批修复后、阶段完整的连续观测数据；多数方法对照和消融可共用这批数据离线完成。**

| 验证内容 | 是否需要重新采集 | 实际需要做的工作 |
|---|---|---|
| 修复后传感器条件下的自然污染、恢复及重复性 | 需要 | 先按既定方案采集三条参考条件与三条扰动条件；这六条是可行性阶段，正式样本数另据采集间变异确定。 |
| 新旧预算比较、仅取消预算质量折扣、两类平均基线 | 不需要为每种方法单独采集 | 补齐离线消融入口后，在相同记录上回放。旧包可用于探索和回归，正式主比较使用新采集。 |
| 自然污染事件、恢复分母、质量/点数分层及标签阈值敏感性 | 通常不需要 | 补评价统计并重新计算；不能靠重算补成原始数据缺失的真实阶段标记。 |
| 同源重复及受控空窗间隔 | 不需要专门录制每个压力档 | 从记录中选择真实观测，受控改变重复次数或时间，明确它们是共享输入的机制实验。若主张真实遮挡后的系统表现，另需实际遮挡/转离采集。 |
| 视场项及其他质量因子的消融 | 原始输入完整且覆盖条件时可离线完成 | 使用记录的 IMU、点云、后验及投影位置重新计算质量；仅改最终融合权重不能代替所有因子的重算。缺少相应运动、距离或视场条件时才需补录。 |
| 不同实例、起点或场景的泛化 | 需要额外采集 | 在固定协议下增加实际观察条件；不能通过同一 bag 增加压力档来替代。 |
| 传感器静止标靶基础修复 | 已验收部分无需重做 | 新采集前确认加载修复插件并核验场景投影；移动扫描关联仍需实际检查。 |
| 计算成本 | 离线融合耗时可复用记录；在线延迟需测量 | 离线回放测融合与内存；新采集时同步测在线端到端延迟和丢帧。 |

同一条新记录可以同时用于完整方法、各消融和平均基线，**不需要每增加一种融合方法就再录一条轨迹**。现有旧包保留用于条件机制验证与回归；其旧量程误差、缺失阶段标记和不足的恢复输入无法通过离线重算变成修复后的完整实验。

正文中的三次/条件及 30–20–90 s 是现有待执行方案，尚不是已完成实验的样本记录。正式稿还需填写实际硬件配置、实际重复次数与目标位姿；不得将当前方案描述改写为已经完成的结果。

## Draft: implemented mapping method

### Quality-aware probabilistic semantic voxel mapping with bounded evidence

**Inputs and map representation.** The system associates RGB semantic predictions with LiDAR returns in a common odometry frame. LiDAR–inertial odometry is provided by the repository's FAST-LIO implementation, and image semantics are obtained with an ADE20K-pretrained SegFormer-B0 model. These are existing components rather than contributions of the present fusion method. [FAST-LIO2](https://arxiv.org/abs/2107.06829), [SegFormer](https://arxiv.org/abs/2105.15203). The indoor ontology comprises floor, wall, door, chair, table, shelf, bed and unknown. Probabilities are aggregated from the checkpoint ontology into these eight classes before sampling the posterior at projected LiDAR locations. The full class distribution is retained rather than replaced with a hard label. The posterior and its source RGB image must share the same image header; points are transformed using the transform at their acquisition time. The map uses 0.10-m voxels, each storing a Dirichlet parameter vector initialized to a unit prior in every class.

**Observation quality.** Each projected point is assigned a quality weight from motion, local point density, sensor range, image position and semantic ambiguity. Motion quality decreases with the root-mean-square angular speed and the root-mean-square deviation of acceleration magnitude from gravity over a 0.15-s IMU window. Density quality is computed from the number of neighboring points within 0.30 m, range quality decreases with squared sensor distance, and semantic quality is derived from normalized predictive entropy. These factors are multiplied to obtain a point weight. The image-position factor is implemented as a quadratic penalty on normalized distance from the image center. Its coefficient is zero in the current indoor configuration, so it is constant and does not affect the present indoor results. The weights are quality proxies rather than calibrated probabilities of correct classification or estimates of independent sample count.

**Separating quality from bounded point support.** For voxel \(v\) in an observation \(t\), let \(N_{v,t}\) be the number of points with finite quality weights, \(r_i\in[0,1]\) their clipped weights, and \(\mathbf p_i\) their class distributions. Zero-weight points remain in \(N_{v,t}\). The within-observation distribution and mean quality are

\[
\bar{\mathbf p}_{v,t}
=\frac{\sum_{i\in(v,t)}r_i\mathbf p_i}{\sum_{i\in(v,t)}r_i},
\qquad
\bar q_{v,t}=\frac{1}{N_{v,t}}\sum_{i\in(v,t)}r_i.
\]

Observations with no positive weight do not update the voxel. Point support is capped before quality is applied:

\[
b_{v,t}=\min(N_{v,t},B),\qquad
e_{v,t}=b_{v,t}\bar q_{v,t},\qquad B=3.
\]

Consequently, once point support reaches the cap, increasing the number of equally low-quality points cannot remove the quality discount. This is a property of the update rule; whether it improves mapping accuracy requires an empirical comparison.

**Source attribution and observation intervals.** A source image is identified by its camera frame and integer image timestamp. Admission is tracked separately for each voxel: reusing an already admitted source does not add evidence to that voxel, while the same image can contribute to newly covered voxels. A bounded history retains 32 source timestamps per voxel and camera; a retirement watermark conservatively rejects older sources. This mechanism handles source reuse without estimating statistical independence between distinct images. For a newly admitted source with retained history, \(\Delta\) is its minimum timestamp distance to a retained source from the same camera. In the static indoor configuration, its interval multiplier is \(s(\Delta)=\min(\Delta/(0.10\,\mathrm{s}),1)\), with unit support for the first source. Thus, a long visibility gap does not amplify a returning observation beyond its own budget. Source admission and interval normalization determine the effective contribution \(e^{\mathrm{eff}}_{v,t}\). Image timestamps determine source support, whereas LiDAR timestamps determine the map observation time.

**Bounded evidence accumulation.** Accepted observations update the parameter vector as

\[
\tilde{\boldsymbol\alpha}_{v,t}
=\boldsymbol\alpha_{v,t-1}
+\lambda e^{\mathrm{eff}}_{v,t}\bar{\mathbf p}_{v,t},\qquad \lambda=1.
\]

Let \(\boldsymbol\alpha_0=\mathbf1\), \(K=8\), and \(\tilde{\mathbf E}=\tilde{\boldsymbol\alpha}-\boldsymbol\alpha_0\). When total concentration exceeds \(C=200\), the accumulated evidence above the prior is proportionally rescaled:

\[
\boldsymbol\alpha_{v,t}
=\boldsymbol\alpha_0+
\min\!\left(1,\frac{C-K}{\sum_k\tilde E_k}\right)\tilde{\mathbf E}.
\]

The predictive class distribution is \(\pi_{v,k}=\alpha_{v,k}/\sum_j\alpha_{v,j}\). The concentration limit includes the prior, leaving at most 192 units above the eight-class unit prior. New observations continue to change relative class support after saturation. Under the static-world assumption, historical evidence is not decayed solely because a surface becomes invisible, and age-based voxel expiry is disabled; spatial and capacity limits remain active. This is a quality-weighted fractional-evidence representation, without a claim that correlated soft network outputs constitute independent Bayesian samples or that its predictive probabilities are calibrated. Persistent misclassification can therefore remain in the map.

## Draft: planned simulation methods — not yet executed

**Study objective and recording protocol.** The primary experiment will test whether separating quality from bounded point support reduces contamination by erroneous observations while retaining recovery from previously incorrect map labels. New captures will use the repaired Livox plugin in the Gazebo Small House environment, with zero evaluation-side range compensation. Before collection, the loaded plugin, representative RGB–LiDAR alignment and moving-scan association will be checked. A separate pilot will define one target instance, a reference pose and an oblique pose; these choices will be frozen before the comparison recordings. The pilot will not enter the outcome analysis.

The first stage will comprise three reference-view recordings and three view-perturbation recordings, with independent simulator and map initialization. Conditions will be interleaved in the predefined order A–B–B–A–A–B. Each recording will contain a 30-s initial reference observation, a 20-s middle observation and a 90-s recovery observation, measured in simulation time. Reference controls will remain at the reference pose; perturbation recordings will move to the frozen oblique pose and return. Transitions will be retained, and each transition will have a 60-s timeout. Stage boundaries, poses and abort reasons will be recorded rather than reconstructed to declare protocol compliance. These six recordings are a feasibility stage; the final confirmatory sample size will be determined from between-recording variability and a prespecified effect of interest, without selecting runs by their outcomes.

**Matched comparisons and ablations.** All fusion variants will replay identical recorded points, quality weights, class distributions, source identities, observation timestamps and pruning events, beginning from an empty map at the same stage boundary. The primary comparator will change only the budget formula to \(e^{\mathrm{old}}=\min(N\bar q,B)\). The prior, total concentration limit and all other update rules will be fixed. A planned additional ablation will set \(e=\min(N,B)\) while retaining the same quality-weighted within-observation distribution, isolating the quality discount on evidence strength. Source-frame averaging and quality-weighted frame averaging will provide additional comparators; their different probability representations and absence of the same concentration cap will be stated explicitly. Ablations of individual quality factors will be reported separately from the evidence-strength ablation because they can change both the within-observation distribution and its weight. No active image-position benefit will be claimed for a zero penalty coefficient.

**Independent reference and coverage.** Evaluation labels will be constructed from simulator geometry and ground-truth poses, independently of network predictions. The existing reference procedure requires agreement between visual and collision surface classes within 0.03 m, with a separation margin of at least 0.02 m from competing classes. A voxel is accepted only when all associated endpoints in the evaluation window resolve to the same class. Unresolved, mixed-class and ROI-crossing voxels will be retained in exclusion counts. Representative image alignment will be reviewed explicitly; automatic overlay generation will not constitute review. Sensitivity will be reported at 0.01-, 0.02- and 0.03-m surface-distance subsets. Per-scan pose interpolation will not be described as per-beam motion compensation. If moving-scan label error cannot be bounded, primary semantic outcomes will use the predefined stationary windows and the motion analysis will be reported separately. This reference covers evaluated surfaces rather than a dense ground truth for the full scene.

**Contamination, recovery and probability quality.** The proposed primary outcome is the proportion of initially jointly correct, reference-valid voxels that are incorrect immediately before the return transition. The initial set will be frozen immediately before the outward transition, so the perturbation period includes the outward movement and the subsequent middle observation. A separate outcome will count voxels that become incorrect at any point during that period, with transition and stationary-stage results distinguished. The shared initial set will be accompanied by each method's full coverage and correct counts. Recovery will be assessed both over all initially incorrect voxels and over a paired common subset. Stable recovery will require six successive positive-contribution updates from distinct source images for which the map prediction remains correct. First stability, stability at the end and later reversions will be distinguished. Counts of absent re-observation, insufficient new sources and no correct recovery input will be retained, including their overlaps. Recovery time will be expressed in simulation time and in admitted new sources; summaries restricted to recovered voxels will be identified as such. NLL, multiclass Brier score, per-class accuracy and explicitly scoped IoU will accompany coverage. High-confidence errors will use a maximum-probability threshold of 0.7, with denominators of both all covered voxels and all erroneous voxels.

**Mechanism and robustness tests.** Recorded correct-to-incorrect and incorrect-to-correct input transitions will be used for controlled tests with source reuse counts of 1, 3 and 10, visibility intervals of 0.2, 5, 30 and 60 s, and seeded point fractions of 25%, 50% and 100%. Artificial reuse and time remapping will be identified as controlled replay rather than new captures. Point subsampling with fixed recorded weights tests the fusion layer; testing the complete density-quality response requires recomputing quality and will form a separate analysis. Results will be stratified by \(N\leq3\) versus \(N>3\), quality bin and target instance. Continued systematic errors, including table misclassification, will remain visible. Each bag will be one recording unit. Paired differences will first be reported per recording, with uncertainty summarized over independently initialized recordings; voxels, frames and stress levels from one bag will not be treated as independent replicates. Fusion latency, end-to-end latency and memory use will be measured separately before making a real-time claim.

## 图片中的要求与当前实现

图片标题为“质量感知的有界证据概率语义建图方法”。据此把待验证主张限定为：**质量与有限点支持分离后，是否在错误污染与纠错能力之间形成更好的取舍。**“减少重复证据”和“更低概率损失”分别需要自己的对照，不能相互替代。

| 图片中的要求 | 当前实现及位置 | 当前可以写到的强度 |
|---|---|---|
| 运动状态、观测距离、局部空间分布、图像位置与语义不确定性共同评价质量 | [reliability_factors.py](/home/yk/ws/src/semantic_mapping/semantic_mapping/runtime/reliability_factors.py:8)；[实际调用](/home/yk/ws/src/semantic_mapping/semantic_mapping/runtime/ga_bsvm_node.py:2129) | 五项函数已实现；室内视场系数为 0，实际为四项非恒定因子。运动是 IMU RMS 代理，局部空间分布是邻域点数；未实现配准协方差、表面入射角或显式遮挡估计。 |
| 观测质量与有限点数支持分离 | [预算函数](/home/yk/ws/src/semantic_mapping/semantic_mapping/runtime/voxel_map.py:319) | 已实现 \(\min(N,B)\bar q\)；可写公式与限幅性质，整体效果仍待主实验。 |
| 低质量观测不能靠高密度获得同等证据 | [帧内聚合](/home/yk/ws/src/semantic_mapping/semantic_mapping/runtime/voxel_map.py:383) | 饱和点支持之后仍保留质量折扣；密度本身也影响质量，因此“固定质量增加点数”和“完整系统改变密度”须分别解释。 |
| 限制同一图像的重复贡献 | [按体素接纳源](/home/yk/ws/src/semantic_mapping/semantic_mapping/runtime/voxel_map.py:435) | 已有受控证据；不是不同图像之间的独立样本估计，也不等于相似视角去相关。 |
| 长时间无有效观测不导致证据不合理增长 | [间隔尺度](/home/yk/ws/src/semantic_mapping/semantic_mapping/runtime/voxel_map.py:198) | 已有受控证据；静态室内不衰减历史，也不为缺失观测补账。 |
| 概率语义体素融合、有界积累 | [Dirichlet 更新与限幅](/home/yk/ws/src/semantic_mapping/semantic_mapping/runtime/voxel_map.py:534) | 已实现分数证据累加、先验保留和总浓度约束；不等于概率已校准或所有旧错误都能快速纠正。 |

已有工作已使用跨视角预测进行概率语义地图融合，因此应把本工作的贡献定位在上述具体证据接纳与预算规则及其验证，而不是笼统声称首次实现概率语义建图。该背景见原始论文 [SemanticFusion](https://arxiv.org/abs/1609.05130)。这不是一次完整的新颖性文献审查。

## Standards

审查固定点为 `main` 的 `d3270870c5ad8b0e5179cab87bb9e4ae16abb6f6`。比较语义为工作区相对 `HEAD` 的 `git diff HEAD`，并读取相关未跟踪 offline 模块和测试；不是分支累计 three-dot 比较。只审查创新点一相关融合、评测和证据入口，不将无关实机文档纳入完整代码审查。来源为仓库 [AGENTS.md](/home/yk/ws/src/semantic_mapping/AGENTS.md)、[领域词汇](/home/yk/ws/src/semantic_mapping/CONTEXT.md) 和 [融合规则](/home/yk/ws/src/semantic_mapping/docs/FUSION_EVIDENCE_BUDGET.md)。最近六条提交标题未提供相关 issue 引用，使用图片和既有实验方案作为本次 spec。

1. **[P2] 部分新增证据链接已断。** [PROJECT_STATUS.md:60](/home/yk/ws/src/semantic_mapping/docs/PROJECT_STATUS.md:60) 与 [FUSION_EVIDENCE_BUDGET.md:473](/home/yk/ws/src/semantic_mapping/docs/FUSION_EVIDENCE_BUDGET.md:473) 仍链接到 `20261015_114045_experiment_foundation_repair/`，该路径现已不存在。实际报告位于 [雷达约 10 cm 的偏差已消除](</home/yk/ws/indoor_benchmark_runs/aws_small_house/雷达约 10 cm 的偏差已消除/README.md>)。仓库 Completion criteria 明确要求 documentation links 通过；断链影响复核，不表示修复结果失效。本稿使用现存路径，未批量改动用户的历史报告。

本次相关已跟踪运行代码的变化仅抽取 `_frame_evidence` 以支持预算替换，与现有深模块接口相符。未发现需要另列的固定 smell baseline 问题；不以未跑格式工具为由宣称整个工作树风格已通过。

## Spec

1. **[P1] 主效果缺少修复后新数据的匹配重复。** 图片要求“增强语义融合结果对观测质量变化的敏感性”；[现有方案](/home/yk/ws/indoor_benchmark_runs/aws_small_house/NEXT_EXPERIMENT_PLAN.md) 要求新六条采集，但现有修复验收只覆盖静止已知几何。旧第二批完整与旧预算的椅子正确数均为 42/85，条件稳定恢复均为 10/25。不能据此声称最终分类或自然纠错提高。需要冻结采集协议、保留全部尝试，并在修复后的相同输入中配对比较。

2. **[P2] 图片的图像位置因素在室内主配置中没有实际作用。** 图片写“图像视场位置及语义预测不确定性等因素”；[indoor 配置第 176 行](/home/yk/ws/src/semantic_mapping/config/semantic_mapping_sim_indoor.yaml:176) 为 `view_edge_penalty: 0.0`，所以对应因子恒为 1。若保留“五因素均发挥作用”的描述，需在独立预试验冻结非零设置并验证其取舍；若沿用当前配置，论文应明确四项活跃因子与恒定视场项。不能只凭函数存在声称该项有效。

3. **[P2] 尚缺仅移除预算质量折扣的消融。** 图片要求“将观测质量与点云数量所提供的证据支持进行区分”。[现有六方法工厂](/home/yk/ws/src/semantic_mapping/semantic_mapping/offline/fusion_feasibility_benchmark.py:21) 包含旧预算、无源、无界间隔和两种平均法，但没有“相同帧内类别分布，仅令 \(e=\min(N,B)\)”这一项。旧预算比较检验的是施加质量与限幅的顺序，不能独立代替质量注入强度的消融；逐项关闭质量因子也会改变帧内分布，回答的是另一个问题。

4. **[P2] 自然污染的预定主要指标尚未形成完整跟踪。** [实验方案](/home/yk/ws/indoor_benchmark_runs/aws_small_house/NEXT_EXPERIMENT_PLAN.md) 要求对不利段前共同正确体素统计“段内曾变错和段末仍错误”。当前 [benchmark](/home/yk/ws/src/semantic_mapping/semantic_mapping/offline/validate_quality_budget.py:277) 提供阶段汇总快照、每 25 帧的汇总曲线和恢复跟踪，尚无自然污染共同初始集合的逐体素曾错计数。汇总正确数不能恢复这个集合的事件历史；应补对应跟踪，或只报告确实能由现有输出获得的指标。

**审查计数：Standards 1 项，最严重 P2（证据入口断链）；Spec 4 项，最严重 P1（缺修复后正式主对照）。Spec 项是方法表述与实验完成度的缺口，不代表发现四处运行算法错误。**

## 仿真还需要验证什么

这里的 P0 表示建立本项主要效果结论前需要补齐；P1 表示进入正式论文比较或扩大结论时需要补齐。它们是工作优先级，不等同于上面代码审查的严重性编号。

| 优先级 | 待回答的问题 | 最小可区分实验 | 必须保留的结果与边界 |
|---|---|---|---|
| P0 | 新数据的空间关联是否可信？ | 重启以加载修复插件；Small House 代表视角核验 RGB–LiDAR；停稳/移动段分别核查真值关联 | 现有 1/2/4 m 静止靶通过可复用，不能替代移动 FAST-LIO/投影验收；新数据零补偿。 |
| P0 | 整体方法是否改善污染—恢复取舍？ | 先完成既定 3 条清晰 + 3 条视角扰动；每条相同输入配对完整与旧预算、两类平均 | 不利段污染、恢复率/时间、NLL/Brier、正常视角代价；六条先用于可行性，不能当成充分多场景证明。 |
| P0 | 改善来自质量、点支持还是限制源/时间？ | 增加仅取消预算质量折扣；分开做旧预算、无源、无界间隔对照；按 \(N\) 与质量分层 | 不把相同预算公式的 \(N\leq3\) 区域当作预算分离效果；所有标签有效区域保留。 |
| P0 | 质量真的对应观测风险吗？ | 运动/距离/点密度/语义歧义分层，必要时逐因子关闭；视场项选择冻结非零验证或收窄表述 | 每类正确/错误质量分布、AUROC 及样本数；全对/全错时 AUROC 未定义。不能把质量直接称正确概率。 |
| P0 | 能否从错误历史恢复，而非仅变得更保守？ | 固定时长持续正确新源回看；同时记录正常建图与先验/浓度一致的比较 | 所有初始错误、正确输入是否足够、曾稳定/最终稳定/回错；源数和时间；不能只报告恢复者中位数。 |
| P1 | 同源限制和空窗限额能否在新数据中复现？ | 新记录上的 1/3/10 次同源与 0.2/5/30/60 s 间隔；正确/错误输入双方向 | 旧数据已有条件证据，不必重做基础修复；自然新图像即使视角相近也不应当作相同源。 |
| P1 | 收益是否依赖单个实例或某个预算？ | 另一把椅子、不同起点/密度；保留 table 失败对照；预先固定少量 \(B\)、\(C\) 敏感性设置 | 按实例/采集汇总，保留失败与无覆盖；检查总浓度接近上限后的纠错迟滞，不宣称静态记忆适用于移动家具。 |
| P1 | 比较和计算代价能否支撑投稿主张？ | 现有两类平均法始终保留；若声称优于已有概率融合，再增加公开方法的匹配融合基线；实测耗时/内存 | 清楚区分对公开方法“融合规则的适配”与其完整系统复现；当前六组不是六个独立数据集，实时性需测量。 |

若最终只写创新点一，导航成功率、碰撞率和主动确认收益不属于本轮必补项；只有论文把本方法收益扩大到导航效果时，才需另设闭环实验。

## 已有证据与本次额外核对

主要结果以当前现存的 [修复后旧包复验报告](</home/yk/ws/indoor_benchmark_runs/aws_small_house/雷达约 10 cm 的偏差已消除/offline_recheck/README.md>) 与其 `validation_summary.json` 为准，旧包仍保留旧传感器误差及推定恢复边界。

| 主张或观察 | 证据 | 状态 |
|---|---|---|
| 传感器基础修复完成 | [实际几何结果](</home/yk/ws/indoor_benchmark_runs/aws_small_house/雷达约 10 cm 的偏差已消除/geometry_after_acceptance/geometry_summary.json>)、[基础摘要](</home/yk/ws/indoor_benchmark_runs/aws_small_house/雷达约 10 cm 的偏差已消除/foundation_summary.json>) | 支持静止已知几何验收；历史记录为 10/10 用例、每例 10 扫描，不是本轮重跑。 |
| 旧包没有最终分类或条件稳定恢复优势 | 完整/旧预算椅子均 42/85，桌子均 0/89；共同有效初始错误 25，最终稳定均 10 | 支持这个阴性结论；全部初始错误均为 133，不能把 25 写成全部错误分母。 |
| 概率损失略有下降 | 完整/旧预算 NLL 2.1941/2.2205，Brier 0.9126/0.9206；高置信错误 19/20 | 单批次局部描述，不能写统计显著改善。 |
| 同源与空窗约束抑制特定错误注入 | 错误源重复 10 次：完整 2/32、无源 19/32；60 s 空窗：完整 2/32、无界 30/32 | 支持受控条件机制；这些压力设置共享一条记录。 |
| 椅子质量有局部排序信息，但不保证正确 | 椅子 AUROC 0.7034；桌子 2117 个帧—体素输入无一次 argmax 正确，平均质量 0.6383 | 局部支持与明确失败边界；质量不是正确概率。 |
| 预算差异在目标区域并非很少触发 | 本轮只读统计 [quality_observations.csv.gz](</home/yk/ws/indoor_benchmark_runs/aws_small_house/雷达约 10 cm 的偏差已消除/offline_recheck/quality_observations.csv.gz>)：椅子 \(N>3\) 为 2394/4536（52.78%），桌子 773/2117（36.51%） | 新的描述性核对，不是新采集；不能用全图约 9.38% 的旧口径直接解释目标区域没有收益。未对没有收益的原因作因果认定。 |
| 修复后正式主实验完成 | 当前没有相应新采集结果 | 需要证据；不能用构建、单元测试或静止标靶通过替代。 |

## Terminology ledger

| 固定用语 | 首次定义 / 符号 | 本稿采用的边界 |
|---|---|---|
| 质量感知的有界证据概率语义建图方法 | 图片中创新点一的原名；代码运行模块称 GA-BSVM | 不另造算法简称，不扩写未给出的 GA-BSVM 全称。 |
| 观测质量 / observation quality | 点权重 \(r_i\)，体素内均值 \(\bar q\) | 不是正确率、独立样本量或已校准概率。 |
| 点支持 / point support | \(b=\min(N,B)\)，\(B=3\) | 不是在质量中再次乘入邻域密度。 |
| 有效贡献 / effective contribution | \(e^{\mathrm{eff}}\)，在源接纳与时间尺度后实际注入 | 与总浓度截断前注入量、截断后净增长区分。 |
| 源图像 / source image | 相机身份与图像纳秒时间戳 | 同一源首次覆盖新体素仍可贡献；不同源不保证独立。 |
| Dirichlet 总浓度 / total concentration | \(\sum_k\alpha_k\leq C=200\) | 包含 8 单位先验；先验以上证据最多 192。 |
| 局部几何参考 / partial geometric reference | 独立场景表面与真值位姿关联 | 不是全场景稠密语义真值。 |
| 稳定恢复 / stable recovery | 六次连续、不同源、正贡献更新后地图预测均正确 | 与六次输入本身正确不同；曾稳定和最终稳定分开。 |
| 独立采集 / independently initialized recording | 一次初始化并录制的 bag | 同 bag 的体素、帧、方法和压力档不增加重复次数。 |

## 实现参数与复现边界

当前参数来自 [semantic_mapping_sim_indoor.yaml](/home/yk/ws/src/semantic_mapping/config/semantic_mapping_sim_indoor.yaml)。新实验应保存实际生效参数，不能仅引用默认 YAML。

| 项目 | 当前值 / 规则 |
|---|---|
| 模型与概率 | `nvidia/segformer-b0-finetuned-ade-512-512`；温度 1.0；8 类完整后验；未在本场景另行拟合校准温度 |
| 运动质量 | \(r_m=\mathrm{clip}(\exp[-\tfrac12((\omega_{\rm RMS}/2)^2+(a_{\rm dev,RMS}/3)^2)],0.2,1)\)，量纲分别为 rad/s、m/s²；IMU 缺失时使用 0.2，不等于观测有效性已通过 |
| 密度质量 | 半径 0.3 m 内邻点数 \(n_i\)，含自身；\(r_d=1-\exp(-n_i/8)\) |
| 距离质量 | \(r_r=\exp[-(d_i/(20\,\mathrm m))^2]\) |
| 视场质量 | \(r_f=\mathrm{clip}(1-\eta\rho_i^2,0.05,1)\)，\(\rho_i\) 为归一化径向图像位置；当前 \(\eta=0\) |
| 语义质量 | \(r_s=0.15+0.85[1-H(\mathbf p_i)/\log8]\) |
| 合成质量 | \(r_i=r_mr_dr_rr_fr_s\)，在体素融合时截为 [0,1] |
| 地图边界 | 0.1 m 体素；半径 30 m；最多 250000 体素；源历史每体素每相机 32 项 |
| 静态时间假设 | `evidence_decay=1.0`，参考周期 0.1 s，`voxel_ttl_sec=0.0`；新观测仍可更新 |
| 概率与决策 | 本稿 NLL/Brier 使用含先验的 \(\pi\)；查询代码另有去先验的证据分布，不能混写为同一置信度 |

## Section outline and writing notes

- 输入与体素表示：交代几何来源、完整后验和先验。
- 质量与有限支持：把主要设计放在预算公式及公平对照上。
- 源归属与时间：独立说明重复数据和空窗的处理。
- 总浓度与静态假设：说明可持续更新及可能保留错误的边界。
- 实验采集与独立参考：说明重复单位、标签和协议。
- 对照与评价：同时覆盖污染、恢复、概率损失及正常条件代价。

**Why this structure:** 先定义实际更新，再描述如何检验，避免把设计性质写成已观察到的收益；把预算分离、同源限制和空窗限额各自绑定对照；把未恢复和 table 阴性结果保留在主解释中。

**Assumptions or missing inputs:**

- 正式目标实例、A/B 位姿与 ROI 尚需修复后预试验冻结；图片提供的是创新描述，没有给出这些实验参数。
- 六条首阶段采集、质量强度消融、污染事件跟踪和逐因子比较尚未执行/补齐；正式样本量、效应阈值与统计方案待预试验后预定。
- 相同场景的重启录制不自动保证独立随机变化。应记录实际种子和扰动来源；确定性重复只反映流程重复性，跨物体/场景证据另行建立。
- 若以“恢复无损”作为结论，需预先指定可接受代价或非劣效界值；未显著变差不等于已证明无损。
- 新实验硬件、CPU/GPU/内存、软件版本、实际输入频率、延迟及丢帧率待运行时记录。
- 未指定期刊、篇幅与最终方法英文名；本稿不声称满足特定期刊的投稿规范。

本轮仅进行了静态代码/证据核对、旧 CSV 的只读统计及本文撰写；没有新采集、Gazebo 启动、模型推理、构建、导航、实机运动、提交或推送。历史 41 项 Python、1 项 C++ 和几何验收记录按历史证据引用，不作为本轮重跑结果。

后续可直接指出需要调整的段落或主张，局部修订即可保留其余已核对内容。
