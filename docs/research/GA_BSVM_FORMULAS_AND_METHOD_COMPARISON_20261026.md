# GA-BSVM 公式导读与已有方法对照

核对日期：2026-10-26（Asia/Taipei）。本文按用户指定的 `research` 技能，以当前工作区代码和一手论文为依据。用途是解释方法及定位差异；不是新的 ScanNet++ 实验报告，也不是穷尽性新颖性调查。ScanNet++ 尚未获批或下载，不能写已有该数据集验证。

开始写入前记录：分支 `main`，HEAD `d3270870c5ad8b0e5179cab87bb9e4ae16abb6f6`；工作区已有代码、文档和离线分析文件的修改，均保留。本文件位于既有 `docs/research/`，专门承载公式与文献对照，避免把未验证的设计目的混入实验结论。

## 先理解方法在做什么

**当前方法在三维融合阶段管理观测的影响：既保留“各类别得到多少支持”，也控制“一次观测允许增加多少支持”。** 图像类别来自现有 SegFormer，三维关联来自现有投影和定位链路；本轮没有修改或训练这些模块。本文把运行模块沿用为 GA-BSVM，不另行扩写这个简称。[系统入口](../../README.md)，[现有方法和命名](QUALITY_AWARE_BOUNDED_EVIDENCE_METHODS_20261024.md)

可以把一个体素理解为地图中的小方格，每个类别在其中各有一本“支持账”。分割模型给出本次观测对各类别的软支持，质量、点数、来源和时间规则共同决定本次记多少账，浓度上限控制历史账目规模。这是帮助理解的类比；实际保存的是分数伪计数，不是真实独立样本数。[地图数据结构与更新](../../semantic_mapping/runtime/voxel_map.py:298)

以下公式专门对应**当前静态室内配置**：八通道（七类及 unknown）、体素边长 0.1 m、单位先验、证据强度系数 1、不按时间衰减历史、单次点支持上限 3、总浓度上限 200。其它 preset 的历史衰减不在这些简化式中。unknown 在当前 profile 中还汇集了未选入七类的物体类别，不能解释为已经校准的“模型不知道”。[室内配置](../../config/semantic_mapping_sim_indoor.yaml:79)，[单图类别映射核查](../../../../indoor_benchmark_runs/image_inspection/20261026_094500_living_room_segformer/README.md)

| 符号 | 含义 | 通俗理解 |
|---|---|---|
| \(v,t,k\) | 体素、观测、类别 | 哪个小方格、哪次看见、什么类别 |
| \(\mathbf p_i\) | 第 i 个投影点的完整类别分布 | 本次看见的内容更像什么 |
| \(r_i\) | 点质量权重，范围 0–1 | 规则认为这份观测值得信多少 |
| \(N,B\) | 体素内点数、点支持上限；当前 B=3 | 同次观测提供多少有限支持 |
| \(e,e_{\rm eff}\) | 原始预算、经过来源/时间规则的有效预算 | 这次获准往账上加多少 |
| \(\alpha_{v,k}\) | 类别 k 的先验及累计伪计数 | 某类别的支持账目 |
| \(\pi_{v,k}\) | 最终地图类别概率 | 归一化后的地图判断 |

符号对应 [质量计算](../../semantic_mapping/runtime/reliability_factors.py:142)、[预算](../../semantic_mapping/runtime/voxel_map.py:319)和[概率读取](../../semantic_mapping/runtime/voxel_map.py:109)。

## 公式逐项解释

### 1. 完整类别概率：保留模型的犹豫

\[
p_{i,k}=\frac{\exp(\ell_{i,k})}{\sum_j\exp(\ell_{i,j})}.
\tag{1}
\]

\(\ell\) 是传入融合层的类别分数；完整后验路径会把采样的类别概率转为等价分数再输入。式 (1) 的作用是得到归一化类别支持。例如“椅子 0.55、桌子 0.40、其余 0.05”比只记录“椅子”保留更多信息，后续不同视角仍能给桌子增加支持。它本身不增加模型辨别能力，也不创造新的正确信息。[softmax 实现](../../semantic_mapping/runtime/voxel_map.py:102)，[完整后验传入路径](../../semantic_mapping/runtime/ga_bsvm_node.py:1991)

### 2. 质量权重：估计这次观测的使用价值

\[
H_i=-\sum_k p_{i,k}\log p_{i,k},\qquad
r_{\rm sem,i}=0.15+0.85\left(1-\frac{H_i}{\log K}\right),
\tag{2}
\]
\[
r_i=r_{\rm motion}\,r_{\rm density,i}\,r_{\rm range,i}\,
r_{\rm view,i}\,r_{\rm sem,i}.
\tag{3}
\]

熵 H 衡量“类别分布有多分散”：几个类别接近时熵高，某一类占绝对优势时熵低。式 (2) 因此使模型越确信的观测获得越高的语义权重，0.15 是该语义因子的下限。**它衡量模型的确信程度，不直接衡量真实正确程度。** 一个把桌子非常确信地识别成地板的预测，也能得到较高语义权重。[质量函数](../../semantic_mapping/runtime/reliability_factors.py:142)

其它因子表达可能影响关联和观测质量的代理信息：

| 因子 | 当前形式或设置 | 目的和限制 |
|---|---|---|
| 运动 | \(\operatorname{clip}(\exp[-\tfrac12((\omega_{\rm rms}/2)^2+(a_{\rm dev}/3)^2)],0.2,1)\)；0.15 s IMU 窗口，角速度单位 rad/s，加速度偏差单位 m/s²。 | 运动较剧烈时降低影响；不是实测配准误差的概率。缺失 IMU 时用 0.2。 |
| 密度 | \(1-\exp(-n_i/8)\)，n 为 0.3 m 内邻点数。 | 稀疏区域少信、密集区域逐渐饱和；密集不证明标签正确。 |
| 距离 | \(\exp[-(d_i/20\,\mathrm m)^2]\)。 | 远距离观测适当减权；并非按真实误差拟合的传感器模型。 |
| 图像位置 | 通用函数为 \(\operatorname{clip}(1-\eta\rho_i^2,0.05,1)\)；当前 \(\eta=0\)，故为 1。 | 当前室内实验没有图像边缘降权；此项也不是表面入射角或遮挡检测。 |

公式和参数来自[共享质量函数](../../semantic_mapping/runtime/reliability_factors.py:8)及[当前室内配置](../../config/semantic_mapping_sim_indoor.yaml:166)。这些代理量的相乘是固定质量规则，不能当作已经估计出联合正确概率。它们是否有利于分类，应由固定输入下的逐因子消融判断；当前不包含 GLFS 的学习权重或 evidential 网络输出。[GLFS 原文](https://arxiv.org/html/2311.10018v1#S5)，[EDL 原文](https://proceedings.neurips.cc/paper_files/paper/2018/file/a981f2b708044d6fb4a71a1463242520-Paper.pdf)

### 3. 帧内分布和证据预算：分开决定“支持谁”和“加多少”

\[
\bar{\mathbf p}_{v,t}=\frac{\sum_{i\in(v,t)}r_i\mathbf p_i}{\sum_{i\in(v,t)}r_i},
\qquad
\bar q_{v,t}=\frac{\sum_{i\in(v,t)}r_i}{N_{v,t}},
\tag{4}
\]
\[
e_{v,t}=\min(N_{v,t},B)\,\bar q_{v,t},\qquad B=3.
\tag{5}
\]

式 (4) 左边负责**类别比例**：本次这一小块整体更像椅子还是桌子；右边负责**平均质量**。式 (5) 再决定本次总影响。点数再多，也先按最多 3 份点支持处理，之后仍保留质量折扣，以免同一视图里的密集点被当作大量独立语义信息。零权重点保留在质量均值的分母里；无正权重时不更新。[帧内聚合与预算](../../semantic_mapping/runtime/voxel_map.py:383)

相对已有预算公式对照：

\[
e_{\rm old}=\min\left(\sum_i r_i,B\right)=\min(N\bar q,B),
\quad
e_{\rm current}=\min(N,B)\bar q.
\tag{6}
\]

| 同次点数 N | 平均质量 | 旧预算 | 当前预算 | 解释 |
|---:|---:|---:|---:|---|
| 2 | 0.2 | 0.4 | 0.4 | 点数未超过支持上限，二者相同。 |
| 20 | 0.2 | 3 | 0.6 | 旧规则的质量加权总和已饱和，当前仍保留质量折扣。 |
| 200 | 0.2 | 3 | 0.6 | 继续增加同质量点不会增加当前预算。 |
| 20 | 1.0 | 3 | 3 | 高质量密集观测仍可用满本次支持上限。 |

这里的“旧”只是离线消融替换的一条预算公式，**不是完整历史系统复现**。[旧预算实现](../../semantic_mapping/offline/fusion_correction_ablation.py:24)

以下是从式 (4)–(5) 直接得到的数学性质，不是新实验：

\[
e\bar{\mathbf p}=\frac{\min(N,B)}N\sum_i r_i\mathbf p_i.
\tag{7}
\]

因此，质量同时参与类别比例与总量，合并后并不是把每个点的质量机械平方。当前注入是对点概率进行线性质量加权，再按点数限幅；\(N\le B\) 时新旧预算一致，\(N>B\) 时更能避免低质量通过数量用满预算。**这个性质保证预算响应，不保证准确率提高**：如果低质量观测恰好更正确，降低它的影响也可能不利。

### 4. 源去重与时间支持：重复处理不能制造新观察

当前静态配置中，对有历史且获准接纳的新源：

\[
s(\Delta t)=\min\left(\frac{\Delta t}{0.1\,\mathrm s},1\right),\qquad
e_{\rm eff}=g_{\rm source}\,s(\Delta t)\,e.
\tag{8}
\]

首次观察令时间支持为 1。重复或已淘汰水位之前的源被拒绝，可用 \(g_{\rm source}=0\) 表示；其它被接纳的源为 1。源身份为“相机身份＋图像时间戳”，按体素维护，所以同一图像仍可给此前没覆盖的新体素提供信息。\(\Delta t\) 对应距最近保留源的时间，而非处理程序的等待时间。[源接纳](../../semantic_mapping/runtime/voxel_map.py:433)，[间隔函数](../../semantic_mapping/runtime/voxel_map.py:198)

目的有两个：一张错误图像反复匹配到点云时，不反复强化同一体素；长期没有看见物体后，重现时只计算当前一份观测，不把空窗补成许多证据。近期源列表上限 32，并配合淘汰水位保守拒绝更老来源；它不是无限历史的精确缓存。[规则与接口](../FUSION_EVIDENCE_BUDGET.md)

这不等于已经解决视角相关性。两张相差 0.5 s、几乎一模一样的新图像仍会各得到完整时间支持；0.1 s 是归一化参数，不是新信息独立性的证明。当前尚未实现相似视角分组或几何遮挡过滤。[实现边界](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)

### 5. Dirichlet 更新、浓度约束与概率：记录支持，防止历史无限变重

令 \(a=1\) 为各类先验，\(\mathbf E=\boldsymbol\alpha-a\mathbf1\) 为先验以上证据。当前证据强度系数为 1，静态无衰减时可以写成：

\[
\widetilde{\mathbf E}_{v,t}=\mathbf E_{v,t-1}+e_{\rm eff}\bar{\mathbf p}_{v,t},
\tag{9}
\]
\[
\mathbf E_{v,t}=\widetilde{\mathbf E}_{v,t}
\min\left(1,\frac{C-Ka}{\sum_k\widetilde E_{v,t,k}}\right),
\quad \boldsymbol\alpha_{v,t}=a\mathbf1+\mathbf E_{v,t},
\tag{10}
\]
\[
\pi_{v,k}=\frac{\alpha_{v,k}}{\sum_j\alpha_{v,j}},\qquad
\widehat y_v=\arg\max_k\pi_{v,k}.
\tag{11}
\]

式 (10) 仅在有正注入时使用。当前 \(C=200,K=8,a=1\)，先验占 8，观测证据最多为 192。[累加及浓度约束](../../semantic_mapping/runtime/voxel_map.py:534)，[概率读取](../../semantic_mapping/runtime/voxel_map.py:109)

式 (9) 把本次预算按类别比例记入账目。式 (10) 超限时按相同比例压缩全部观测证据，保留先验，使历史不能无限压过未来输入。它没有识别并专门删除错误历史；新输入仍可能正确，也可能错误。式 (11) 将支持转换成类别判断。Dirichlet 是这里的概率表示框架；普通相关 softmax 被当成分数证据，不能据此声称它们是独立贝叶斯样本，也没有另行训练 Dirichlet 网络。[既有方法表述](QUALITY_AWARE_BOUNDED_EVIDENCE_METHODS_20261024.md)，[EDL 的不同训练机制](https://proceedings.neurips.cc/paper_files/paper/2018/file/a981f2b708044d6fb4a71a1463242520-Paper.pdf)

两条直接数学推论有助于理解准确率为什么可能接近平均法：

1. 对同一非零证据 \(S=\sum_kE_k\)、\(\mathbf m=\mathbf E/S\)，含先验概率是
   \[
   \boldsymbol\pi=\frac{Ka}{Ka+S}\frac{\mathbf1}K+
   \frac S{Ka+S}\mathbf m.
   \tag{12}
   \]
   对称先验把分布拉向均匀，但不改变最大类别。**单独调整对称先验，不能纠正这一份固定证据的类别。** 在未触发浓度约束时，m 就是按有效预算加权的观测平均；限幅会改变后续历史的相对影响。
2. 历史已经达到证据上限 192 后，每次新增预算为 e 时，证据分布满足
   \[
   \mathbf m_{\rm new}=\frac{192}{192+e}\mathbf m_{\rm old}
   +\frac e{192+e}\bar{\mathbf p}.
   \tag{13}
   \]
   因而它仍能改变历史，但最大 e=3 时，新观测增益只有约 1.54%。较强的稳定性也可能对应较慢的纠错；这只是恒定饱和条件下的推导，不是实测恢复时间。[已有饱和推导及未饱和失败个案](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)

### 6. 不确定性：同时观察“类别是否模糊”和“支持是否充分”

\[
U_v=0.7\frac{H(\boldsymbol\pi_v)}{\log K}
+0.3\frac K{\sum_k\alpha_{v,k}},\qquad
\mathrm{confidence}_v=1-U_v.
\tag{14}
\]

第一项关心最终类别比例是否模糊，第二项关心累计支持是否少；当前单位先验时无观测的第二项为 1，支持增加后减小。\(K/\sum\alpha\) 与 EDL/主观逻辑中的无知质量形式一致，但本项目的证据来源、训练方式不同，0.7/0.3 的组合是固定启发式。[当前读取函数](../../semantic_mapping/runtime/voxel_map.py:139)，[Sensoy 等式 (1)–(2)](https://proceedings.neurips.cc/paper_files/paper/2018/file/a981f2b708044d6fb4a71a1463242520-Paper.pdf)

因此，`confidence=0.8` 不能直接解释为“有 80% 概率分类正确”，它也不等于 \(\max_k\pi_k\)。反复收到一致的错误类别时，二者都可能显得有信心。当前还提供去先验的证据分布用于类别查询，并由最小证据等条件另行约束；评测的含先验分布和查询分布应明确区分。[查询用证据分布](../../semantic_mapping/runtime/voxel_map.py:117)，[查询条件](../../semantic_mapping/runtime/ga_bsvm_node.py:1487)

## 哪些变化可能改善准确率

以下是公式推导和现有代码支持的判断，**不是新的实验结论**：

| 改动 | 能否改变类别 | 原因 |
|---|---|---|
| 改变质量排序或点支持预算 | 能 | 不同观测对竞争类别的相对影响发生变化，方向未必有利。 |
| 排除重复来源、错误关联，或加入不同视角的新信息 | 能 | 参与累计的类别支持发生变化；当前只完成同源接纳，不含后两项完整机制。 |
| 采用不同的历史浓度限制，继续接收后续输入 | 能 | 后续新证据相对历史的影响发生变化；单次同比例压缩当前证据不改变当前 argmax。 |
| 对同一固定证据改变对称先验 | 不能 | 所有类别同时加相同数，排序不变。 |
| 对最终地图分布做正标量温度校准 | 不能 | 正标量缩放不改变最终类别排序；输入端校准再融合则另当别论。 |

代码对应式 (4)–(14)；温标性质依据[Guo 等](https://proceedings.mlr.press/v70/guo17a.html)。

所以，若当前目标只是小幅提高分类准确率，应优先检查质量是否正确区分好坏观测，以及投影与视角是否提供了更可靠的类别支持。仅把所有概率变平，或继续统一降低预算，并没有类别提升保证。[已有预算翻转和类别质量诊断](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)

## 文献：哪些已有先例，哪些是当前实现的具体选择

下列比较只针对融合机制。论文的完整网络、配准、空间表示、训练数据及评价协议各不相同；不能由融合公式不同推出完整系统更优。

### P1. SemanticFusion：多视图概率融合已有明确基础

McCormac 等，ICRA 2017。原文 III-C 式 (1) 将历史类别概率与当前图像类别概率相乘，再归一化；地图元素是 surfel，另用 CRF 正则。因此，“将二维语义概率融合到三维地图”不是本项目的新颖点。本项目的差异要落在加性伪计数、具体质量预算及源接纳规则上，而不能笼统写成首次概率融合。[原文 III-C/D](https://arxiv.org/html/1609.05130v2#S3.SS3)

### P2. Bayesian Spatial Kernel Smoothing：Dirichlet 计数并非新概念

Gan 等，2020。III 节式 (2) 采用 `alpha = alpha0 + 类别计数`；式 (4) 给出 `alpha/sum(alpha)` 的均值与方差，IV 节用空间核扩展邻域推断。其原始输入是经 argmax 得到的 one-hot 标签。本项目保留软分布，并控制帧级支持与历史浓度；这些是更新方式和工程约束的区别，不应声称新发明 Dirichlet 语义地图。[作者托管原文 III–IV](https://robots.engin.umich.edu/publications/ganlu-2020a.pdf)

### P3. Evidential Deep Learning：同样的符号不代表同样的信息来源

Sensoy 等，NeurIPS 2018。该文训练网络输出非负证据，使用 `alpha=e+1`、`u=K/sum(alpha)` 表达主观意见。当前项目从普通 softmax 及人为质量规则累积伪计数，没有训练 evidential 输出头。故当前总浓度可解释为“本规则累计的支持量”，不能直接宣称已经获得该文训练得到的模型不确定性，也不能把 `1-u` 当作已经校准的正确率。[原文第 3–4 节](https://proceedings.neurips.cc/paper_files/paper/2018/file/a981f2b708044d6fb4a71a1463242520-Paper.pdf)

### P4. Robust Fusion：降低过度自信观测影响已有直接先例

Morilla-Cabello 等，2023。III-C 式 (6) 把观测与均匀分布混合，式 (7)–(10) 利用 MC-dropout 的 epistemic 方差构造浓度并调节乘积更新。当前项目采用单次普通分割、启发式质量及加性伪计数，机制不同；但“不确定性降权”与“抑制高置信离群预测”本身已有研究。该文也指出正则化会使地图需要更多观测才能确定类别。[原文 III-B/C](https://arxiv.org/html/2303.07836v2#S3.SS3)

### P5. GLFS：几何权重、融合策略与地图校准已有联合学习方法

Marques 等，ICRA 2024。已核对预印本 IV–V：它分析重复计数、视角偏置及离群敏感性，并统一平均、几何均值、概率乘积，学习类别温标和类别/距离/入射角权重。当前项目选择可解释的固定预算，不需要这套额外融合训练；这不自动表示更准、校准更好或更快。二维校准也不能代替最终地图校准。[原文 IV–V](https://arxiv.org/html/2311.10018v1#S5)，[作者官方代码与会议归属](https://github.com/joaomcm/Semantic-3D-Mapping-Uncertainty-Calibration)

### P6. Evidential Semantic Mapping：完整软分布和不确定性控制也有先例

Kim、Seo、Min，2024。III-B 训练 evidential 分割网络；III-C 式 (12)–(15) 保留完整类别分布进行分数更新，并用不确定性过滤观测和调节空间核。当前项目没有该网络及不确定性空间核，其针对 LiDAR 帧内支持、源身份、时间支持和总浓度的具体规则应独立描述。不能仅凭使用完整概率分布主张首创。[原文 III-B/C](https://arxiv.org/html/2403.14138v1#S3.SS3)

### P7. 温度校准：让置信度更合理与让类别更正确是两个目标

Guo 等，ICML 2017。该文在独立验证集上拟合温度，以调整预测置信度。同一最终分布经正标量温度变换，argmax 保持不变，因此地图端温标不能单独提高分类准确率或 IoU；若温标作用在每帧前端，经过后续融合后是否改变地图类别则需另测。当前工作尚未完成独立地图概率校准。[原文与正式书目信息](https://proceedings.mlr.press/v70/guo17a.html)

## 比较时可以直接使用的解释

| 比较对象 | 它主要怎样累计信息 | 当前方法的具体区别及其边界 |
|---|---|---|
| 硬标签多数投票 | 每次只给最大类别一票。 | 保留各类软概率，可保留次高类别支持；不能保证原分割错误会被修正。[P5](https://arxiv.org/html/2311.10018v1#S5.SS1) |
| 概率算术平均 | 每个观测分布等权相加后平均。 | 分配不同强度，并保留先验及浓度状态；权重排序若错误，分类也会变差。平均是需要认真保留的强对照。[P5](https://arxiv.org/html/2311.10018v1#S5.SS1) |
| 一般质量加权平均 | 用非负质量给观测分布加权。 | 忽略先验、源接纳与浓度截断时，当前加性伪计数的类别分布就有相同的加权平均结构；“质量加权”本身不能构成充分差异。[P2](https://robots.engin.umich.edu/publications/ganlu-2020a.pdf)、[当前更新代码](../../semantic_mapping/runtime/voxel_map.py:383) |
| SemanticFusion 类递归乘积 | 不断乘入新的类别概率。 | 当前加性累计不会以同样方式把重复的轻微偏向变成极端概率，但仍会累计系统性错误。[P1](https://arxiv.org/html/1609.05130v2#S3.SS3)、[P5](https://arxiv.org/html/2311.10018v1#S4) |
| EDL / evidential BKI | 从专门训练的网络取得证据或不确定性，再更新。 | 当前依靠普通分割和固定质量函数，没有相同的信息来源及训练目标。[P3](https://proceedings.neurips.cc/paper_files/paper/2018/file/a981f2b708044d6fb4a71a1463242520-Paper.pdf)、[P6](https://arxiv.org/html/2403.14138v1#S3.SS3) |
| GLFS | 学习融合门控、观测权重和校准。 | 当前规则直接指定、便于逐项消融；是否取得更好的准确率与计算代价，需要匹配输入实测。[P5](https://arxiv.org/html/2311.10018v1#S5.SS4) |

## 对方法定位的研究判断

**以下是依据代码和上述文献作出的定位推断，不是文献已证明本项目有效：**更可辨认的研究问题是：在静态室内语义建图中，如何在保留软类别支持的同时，把“观测质量”“有限点数支持”“重复来源接纳”和“历史累计强度”分开控制，检验这种预算设计能否取得较好的污染—纠错取舍。[当前预算和更新](../../semantic_mapping/runtime/voxel_map.py:319)，[既有方法草稿](QUALITY_AWARE_BOUNDED_EVIDENCE_METHODS_20261024.md)

相对本项目旧预算 `min(sum(r_i),3)`，现行 `min(N,3)*mean(r_i)` 的直接差异是：先限制点数支持，再保留质量折扣。此处“旧预算”指离线消融里的一条预算公式，不代表复现了另一个完整旧系统，更不代表当前 Git 修改中新换入了该公式。[预算消融实现](../../semantic_mapping/offline/fusion_correction_ablation.py:24)，[现行实现](../../semantic_mapping/runtime/voxel_map.py:319)

需要保留三条边界：低熵只说明分布集中，不足以识别高置信错误；同一图像去重不等于不同图像的相似视角去相关；对称先验和同比例浓度截断本身不会改变当前最大类别。若目标是提高准确率，需要质量排序、来源选择或新增观测使正确类相对竞争类的累计支持发生有利变化。[质量函数](../../semantic_mapping/runtime/reliability_factors.py:142)，[源接纳与浓度截断](../../semantic_mapping/runtime/voxel_map.py:433)，[先验与错误边际诊断](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)

## 现有证据和 ScanNet++ 尚缺数据时的表述

当前可以解释和验证公式性质，ScanNet++ 尚无下载权限不影响这项工作；但真实场景的类别收益需要实际观测和独立标签。既有第三条 Gazebo 局部参考比较如下：

| 指标 | 当前完整方法 | 算术平均 |
|---|---:|---:|
| 最终参考一致体素 | 324/560（57.86%） | 325/560（58.04%） |
| 参考出现类别的局部 mIoU | 0.37521 | 0.37882 |
| 错误且最大类别概率≥0.7 | 22 | 34 |
| NLL | 1.59910 | 1.31273 |
| 多类别 Brier | 0.71525 | 0.59361 |

来源：[原始汇总 CSV](../../../../indoor_benchmark_runs/aws_small_house/20261025_132217_经典融合对比_uc4r7ydy/final_metrics.csv)，[现有配对诊断及口径](SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md)。这是已存记录的引用，本轮没有重跑实验。六方法共享质量加权帧内后验与源接纳，因此该对照隔离的是时间融合规则，不能证明全部质量或去重模块各自带来收益；三条采集流程也不是同一冻结协议的独立重复。[对照代码说明](../../semantic_mapping/offline/compare_classical_fusion.py:1)

合适的表述是：**当前规则针对重复观测及低质量密集输入控制证据累计；既有局部比较中高置信错误较少，但尚未显示稳定的分类精度优势，概率评分也并非全面领先。** 设计目的、受控数学性质、真实分类结果应分别写明，不能用其中一个替代其它两个。

后续数据范围仍为用户指定的 **1–2 个 ScanNet++ 场景**：先确认共同类别与几何关联，再让全部方法使用相同观测，报告准确率、逐类 IoU/mIoU 和错误图；可用第二个场景检验冻结参数后的表现。多物体图像能增加可检查类别和混淆，但不会自动使融合有效：当前七类未覆盖的沙发、电视等还需明确映射；同一张图重复输入也不能替代多视角数据。具体文件和接入边界沿用[小样本方案](SCANNETPP_FUSION_FEASIBILITY_20261026.md)，本轮不扩展数据范围。

本轮只新增此文献与方法解释笔记，核对公式、代码位置、既有 CSV 和本地链接；没有新训练、ScanNet++ 下载或测试、Gazebo 采集、运行代码修改、构建或硬件运动。技术细节以明确标注的原文版本为准；本次 GLFS 作者托管会议 PDF 抓取超时，公式核查使用 arXiv v1，会议归属及发布代码由作者仓库确认。
