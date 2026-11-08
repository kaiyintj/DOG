# GA-BSVM 贡献边界：一手文献核查

日期：2026-11-05，Asia/Taipei。范围：为本轮算法冻结与独立场景验证提供文献边界；不是新算法、独立实验结果或穷尽性新颖性调查。按 `research` 技能查阅五个一手来源及当前工作区代码。主代理已记录分支 `main`、HEAD `d3270870c5ad8b0e5179cab87bb9e4ae16abb6f6` 和已有修改；本子任务只新增本文，不修改运行代码。

## 结论

**概率融合、Dirichlet 语义计数、质量加权、累计权重限幅和位姿投影关联都已有充分先例，不能单独作为新的核心算法贡献。** 当前可准确描述的差异是若干具体接纳和预算规则的组合；其是否形成有价值的贡献，取决于冻结协议下是否呈现可重复、超出强对照的收益。[SemanticFusion](https://arxiv.org/html/1609.05130v2#S3.SS3)、[S-BKI](https://arxiv.org/html/1909.04631v2#S3)、[GLFS](https://motion.cs.illinois.edu/papers/ICRA2024_Marques_OverconfidenceSemanticMapping.pdf)、[KinectFusion](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/ismar2011.pdf)

“未在这五篇中找到完全相同公式”只说明本次核查范围内的差异，**不是首创性证明**。本文不建议增加候选、搜索参数或重启已经停止的 Small House B1 路线。

## 五个一手来源及其直接证据

| 来源 | 核到的内容 | 对本项目的约束 |
|---|---|---|
| McCormac 等，SemanticFusion，ICRA 2017；原文 III-C 式(1)、III-D | 每个 surfel 存类别分布；通过估计位姿投影建立对应，递归相乘后归一化；另有空间 CRF。 | 二维概率向三维地图融合、跨帧递归 Bayes 与空间关联不是新概念；本项目并未复现其完整系统。[原文](https://arxiv.org/html/1609.05130v2#S3.SS3) |
| Gan 等，Bayesian Spatial Kernel Smoothing for Scalable Dense Semantic Mapping，RA-L 2020；III 式(1)–(4)、IV | 类别计数加到 Dirichlet 先验，读取均值与方差，并通过空间核利用邻域；该文观测为 one-hot。 | Dirichlet 语义地图不是新贡献；当前软概率分数更新与其输入不同，但不是重新发明共轭计数。[原文](https://arxiv.org/html/1909.04631v2#S3) |
| Sensoy 等，Evidential Deep Learning，NeurIPS 2018；§3 式(1)–(2)、§4 | `alpha=e+1`、`S=sum(alpha)`、`u=K/S`、预测均值 `alpha/S`；网络通过专门目标学习证据。 | 当前 `K/S` 不能单独称新不确定性；本项目普通 SegFormer 后验加启发式质量并不等于 EDL 训练。[原文](https://proceedings.neurips.cc/paper_files/paper/2018/file/a981f2b708044d6fb4a71a1463242520-Paper.pdf) |
| Marques 等，On the Overconfidence Problem in Semantic 3D Mapping，ICRA 2024；IV、V | 讨论跨视图相关、离群与视角分布偏置；比较递归 Bayes 和算术均值等，GLFS 学习校准、权重与融合。 | “概率更平”“重复会过置信”“质量加权”都不足以建立新的贡献；算术均值是必须认真保留的对照。[作者会议论文](https://motion.cs.illinois.edu/papers/ICRA2024_Marques_OverconfidenceSemanticMapping.pdf) |
| Newcombe 等，KinectFusion，ISMAR 2011；§3.3 式(11)–(13) | 几何 TSDF 使用加权递推平均，对累计权重设置上限。 | 限制历史累计强度已有建图先例；它是几何权重截断，并非与本项目保留先验的 Dirichlet 比例压缩完全相同。[作者机构托管原文](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/ismar2011.pdf) |

## 当前机制可以怎样写

以下“判断”是将原文与当前实现对照后的推断；不表示文献已经证明 DOG 有效。实现以当前工作区为准，HEAD 本身不能代表尚未提交的算法状态。

| 当前机制 | 代码事实 | 可支持的论文表述与边界 |
|---|---|---|
| SegFormer 完整后验与类别汇聚 | 当前类别映射由 [semantic_profile.py](../../semantic_mapping/runtime/semantic_profile.py) 和 [segformer_core.py](../../semantic_mapping/runtime/segformer_core.py) 提供。 | 它们是输入与本体适配。前端模型、softmax 和完整概率不能算本项目新的融合理论。映射修正必须共同应用于全部方法。 |
| 点级质量 | [reliability_factors.py](../../semantic_mapping/runtime/reliability_factors.py) 将运动、密度、距离、图像位置及语义熵代理相乘。 | “按质量加权”属于已有方向；当前固定乘积可以如实说明，但没有由此得到正确概率的保证。熵低的系统性错误仍可能高权。与 GLFS 的学习权重和训练目标须区分。 |
| 帧内支持限制 | [voxel_map.py](../../semantic_mapping/runtime/voxel_map.py) 的 `_frame_evidence` 为 `min(N,B)*mean(q)`；帧内类别为质量加权均值。 | 可论证点数超过 B 后仍保留质量折扣。它与旧式 `min(sum(q),B)` 的区别是本项目的具体预算设计，不是已证实的分类提升。此次五篇未建立相同公式的优先权结论。 |
| 同源身份去重 | 同文件逐体素记录相机身份和图像纳秒时间戳；近期列表及淘汰水位控制再次接纳。 | 可称输入来源接纳与重复处理幂等性。**同一 ID 去重不等于不同图像去相关**，相似视角的新时间戳仍可累计。五篇未核到完全相同实现，也未足以证明该工程规则首创。 |
| 跨帧时间支持 | 静态配置中，新源按最近保留同相机源的间隔使用 `min(dt/0.1s,1)`；长空窗不外推新观测。 | 可写成有界采样支持规则；0.1s 不是独立性阈值。只有实际触发的压力条件才能支持相应机制结论。 |
| 总证据上限 | 同文件将先验以上证据同比例压缩到固定预算，保留对称先验。 | “有界累计”本身不足以区分已有工作；具体先验保留方式可明确说明。未触顶实验不能证明上限带来收益。KinectFusion 仅提供广义先例，不构成公式等同。 |
| Dirichlet 更新与读出 | `alpha += e_eff*p_bar`，再读 `alpha/sum(alpha)`；启发式置信结合归一化熵和 `K/S`。 | 可称质量加权分数伪计数；不宜声称相关 softmax 已成为独立贝叶斯样本，也不能从 Dirichlet 形式推出经验校准。EDL 的信息来源不同。 |
| 三维空间关联 | 同文件按 `floor(point/voxel_size)` 取键；几何投影与地图坐标变换由既有前端链路提供。 | 体素量化和位姿关联属于基础。空间软关联等离线候选须与当前在线硬关联分开，不能混入完整 GA-BSVM 定义。 |

## 如何解释本轮四个对照

1. **B0 算术均值**与 **B1 递归 Bayes**是现成强基线；B1 的概率恶化不能自动证明 B2 的独特贡献，尤其当 B0 同样避免乘积过置信。上述 GLFS 已讨论这个比较。
2. **B2 当前完整 GA-BSVM**若只比 B1 好、未比 B0 好，不支持“一般语义建图精度领先”。机制收益仍需独立的重复源、有效支持、损伤和纠错结果。
3. **B3 匹配先验与浓度的平均**用于排除普通收缩解释。同一对称先验和同一总浓度不意味着相同类别权重；共同覆盖域上 B2 与 B3 的差异才能帮助判断质量/预算是否提供额外信息。这是当前更新式的代数解释，而非新增候选。[已有公式对照](GA_BSVM_FORMULAS_AND_METHOD_COMPARISON_20261026.md)
4. 在没有压缩和历史衰减的区间，去先验后 B2 的类别方向仍为有效预算加权均值；增加 Dirichlet 名称不会改变这个结构。对称先验改变置信但不改变固定证据的类别排序。[实现](../../semantic_mapping/runtime/voxel_map.py)

## 与实验结论的衔接

[项目状态](../PROJECT_STATUS.md) 已记录单开发场景、重复源受控回放以及多个停止候选。它们是不同范围的既有证据，不能删掉负结果，也不能被本文的文献核查升级成跨场景优势。算法静态检查、预算数值闭合与已有单场景结果均不能替代新的独立场景配对结果。

研究判断须由主批次给出：

- 独立场景上精度与概率评分均稳定胜过 B0/B3，才有继续论证当前核心算法的依据；少量场景仍只支持有限外推。
- 若只存在精确同源复制的不变性，可将其保留为系统性质；还不足以把通用去重包装成核心创新。若存在明确、可重复、超出 B0/B3 的特定机制收益，应按该条件收窄主张。
- 若没有足够独立数据或结果不占优，适合 **REPOSITION 当前 GA-BSVM 的论文定位**，将其保留为可审计的系统基础；这不等于终止整个 DOG 项目，也不是允许立即引入另一候选。
- Gazebo 后续可以承担固定任务预算下的语义查询、目标定位/拒识、证据不足时保持未知等系统验证；导航成功、联合地图与安全验收须另立协议，不能用当前 B1 失败或静态 GT 代理替代。

本文未运行实验、模型推理、训练、数据下载、Gazebo、Nav2 或硬件。仅检查本文内容、本地链接与空白差异；最终独立数据是否存在、配对数值及 CONTINUE/REPOSITION/STOP 决定由本轮主批次补齐。
