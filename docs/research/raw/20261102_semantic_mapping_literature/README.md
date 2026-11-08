# 与当前语义融合主线相关的文献筛选

检索日期：2026-11-02（Asia/Taipei）。一次性检索，使用 nature-literature-pipeline；归档仅新增本 raw 批次，未改代码、既有研究稿或知识库，未创建定时任务。

## 结论与阅读顺序

当前最值得补读的是 **E²-BKI → EvidMTL → SEE-CSOM**：分别对应局部几何核的跨边界传播、相似视角重复支持、连续推断的过度膨胀。这是针对本项目现状的阅读建议，不是已验证的改进方案。GLFS、ConvBKI 和 Robust Fusion 仍是直接相关的既有基础，不因本轮强调新增文献而降低其地位。

| 本轮新增阅读优先级 | 文献及年份 | 六维总分 | 最值得看的内容 | 来源层级与笔记 |
| --- | --- | ---: | --- | --- |
| 1 | E²-BKI，RA-L 2026；2025 首发预印本 | 85/100 | 顺应局部几何的各向异性核；区分语义、空间、观测的不可靠性 | 全文来源，核查方法与实验；[笔记](Kim2026_椭球核_几何对齐_语义证据.md) |
| 2 | EvidMTL / EvidKimera，IROS 2025 | 84/100 | 深度可靠度与语义证据分开处理；相似视角折扣 | 全文来源，核查 v3 方法与表 III；[笔记](Menon2025_深度可靠度_视角折扣_证据融合.md) |
| 3 | SEE-CSOM，TIE 2024 | 81/100 | 冗余体素过滤、自适应核长及边界保护 | 作者主页与代码已核查，正式全文未成功读取；[笔记](Deng2024_边界保护_自适应核_连续建图.md) |
| 4 | Memory-Efficient Real Time Many-Class 3D Metric-Semantic Mapping，IROS 2025 | 78/100 | ScanNet++、SegFormer 与多种融合强对照；压缩的代价如何评价 | 作者全文，核查方法与实验；[笔记](Nadgir2025_多类融合_内存压缩_评价对照.md) |
| 5 | LatentBKI，RA-L 2025 | 77/100 | 将空间概率融合扩展到视觉语言特征；服务以后 CLIP 分支 | 全文来源，核查方法与表 I/II；[笔记](Wilson2025_开放词表_潜空间_概率融合.md) |

“新增”指本地既有研究稿中未检索到这些题名或方法名，不保证用户此前从未阅读。五篇中四篇核查了原文相关章节；SEE-CSOM 不能标记为全文精读。评分只是本任务的筛选判断，不是客观论文质量分数。

## 与项目现状的连接

依据[本机 11 月 2 日实验](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261102_质量视角几何改进/README.md)：共同 desk→table 修正后，原融合七类 mIoU 为 38.083%，几何/RGB 候选为 38.140%，但 table/shelf 下降，NLL、Brier 和高置信错误没有改善。数据已可用；固定 64 帧、一个开发场景。不能把共同前处理收益归为融合收益，也不能把目前结果称为跨场景验证。

| 当前问题 | 优先文献 | 可能借鉴的部分（本报告推断） | 必须保留的区别 |
| --- | --- | --- | --- |
| table/shelf 被邻域平滑伤到 | E²-BKI、SEE-CSOM | 按局部结构限制支持范围；分别检查边界、内部与小对象 | 当前已有法向/切平面/RGB核，仅换成椭球形不能自动构成新贡献 |
| 重复视角让同一错误获得更多支持 | EvidMTL、GLFS | 让“新帧数”与“新增信息量”分开；审查折扣是否错杀正确新观测 | 本地视角限额已失败，原文不能推翻这项负结果；不是重新套一个阈值就会成功 |
| 单帧确信程度不代表观测正确 | EvidMTL、Robust Fusion、GLFS | 区分概率向量、预测可靠度和几何可信度 | softmax、Dirichlet证据网络与 MC-dropout 方差不是相同输入 |
| 融合方案只和弱基线比较 | Many-Class Mapping、GLFS | 保留算术平均、直方图、相同空间核和共同输入；同时报分类与概率指标 | 论文的训练/类别体系与本地不同，表中数字不能直接并排排名 |
| 以后恢复 CLIP／语言查询主线 | LatentBKI、OpenVox、ConceptFusion | 特征分布、实例关联与空间记忆 | 是后续路线，不要求现在替换七类地图或重训模型 |

## 既有直接相关基础：继续保留

以下已在本地 10 月 26–28 日材料中讨论，本轮只核对入口，不重复生成完整精读笔记。

- [GLFS / On the Overconfidence Problem in Semantic 3D Mapping，ICRA 2024](https://arxiv.org/abs/2311.10018)：地图端融合与校准；[作者代码](https://github.com/joaomcm/Semantic-3D-Mapping-Uncertainty-Calibration)。本项目讨论观测权重和地图置信度时，应优先对照它。
- [ConvBKI，T-RO 2024](https://arxiv.org/abs/2310.16020)：可学习的逐类别空间核；[S-BKI，RA-L 2020](https://arxiv.org/abs/1909.04631)：连续空间核推断的基础。
- [Robust Fusion for Bayesian Semantic Mapping，IROS 2023](https://arxiv.org/abs/2303.07836)：利用模型不确定性降低离群观测影响；完整迁移需要相应的不确定性输入。
- [SemanticFusion，ICRA 2017](https://arxiv.org/abs/1609.05130)：概率多视图融合及几何/外观正则的经典基础。
- [Evidential Semantic Mapping，2024](https://arxiv.org/abs/2403.14138)和[其 DST 后续工作，2024](https://arxiv.org/abs/2405.06265)：证据可靠度与空间影响的结合；后者不是前者的同一 arXiv 新版本。

## 方向相似、暂不进入本轮前五

| 文献 | 相似点 | 当前优先级较低的原因／核查范围 |
| --- | --- | --- |
| [CrossMaps，2026](https://arxiv.org/abs/2606.16935) | 几何/语义/时间置信度、多视角一致性、长短期记忆 | 查阅方法节。使用 CLIP 和俯视网格，任务与当前闭集表面分类不同；不能将其“confidence”直接当校准概率 |
| [PUF，2026](https://arxiv.org/abs/2607.07170) | 用概率关联向候选节点分配 Dirichlet 证据 | 查阅摘要与方法概述。面向对象/关系场景图，尚不是本项目逐体素分类的强对照；训练自由指融合框架 |
| [OpenVox，2025 首发](https://arxiv.org/abs/2502.16528) | 实例概率体素、跨帧关联与地图更新 | 摘要与作者代码入口。适合未来实例记忆；作者仓库 About 与其他出版入口年份存在不一致，正式引用应再核对会议条目 |
| [FM-Fusion，RA-L 2024](https://arxiv.org/abs/2402.04555) | 从开放集标签融合到闭集语义；实例过分割修正 | 摘要级核查。实例检测/分割前端不同，不能直接复用其 mAP 作为地图分类收益 |
| [FUS3DMaps，2026](https://arxiv.org/abs/2605.03669) | 体素和实例双层融合 | 摘要级核查；更偏开放词表和大尺度扩展 |
| [Efficient Continuous Semantic Mapping based on Spatio-Temporal Awareness，2026](https://arxiv.org/abs/2606.22672) | 熵控制核长，时间衰减计数 | 已查方法/实验节，降级为待核。式 (12) 标作 OA 的分母为 Σ(TP+FP+FN)，不是通常的总体准确率；不能直接采用该列结论。高熵增大核长也可能伤本项目的边界 |
| [Selective Learnable Discounting in Deep Evidential Semantic Mapping，2025](https://www.mdpi.com/2079-9292/14/23/4602) | 按局部质量折扣证据 | 出版社检索结果包含 §4.13：主要为合成数据、单帧，尚未验证多帧融合；题名匹配度高，证据强度不足以优先复现。全文直接打开遇到 429 |
| [Uncertainty-Informed Active Perception for Open Vocabulary Object Goal Navigation，2025](https://arxiv.org/abs/2506.13367) | 把不确定性用于主动观测与导航 | 摘要级核查；更适合分类融合取得证据后的下游路线 |

其他候选见 [30 篇候选与六维原始分数](candidates.csv)。不引用聚合站的自动总结作为方法或数值证据。

## 检索与筛选记录

检索围绕四组词：semantic mapping + uncertainty/fusion；correlated observations/viewpoint discounting；adaptive/anisotropic kernel + semantic boundary；ScanNet++ + semantic fusion，以及 open-vocabulary probabilistic mapping。覆盖经典基础与截至检索日能找到的 2025–2026 工作。这是有目的的筛选，不是穷尽性系统综述。

实际来源为 arXiv 原文/摘要、作者托管论文与主页、CVF 正式论文页及作者代码。未运行 OpenAlex/Crossref/Semantic Scholar 批量 API，也未声称引文统计完备。按 DOI、arXiv ID 去重；无 OpenAlex ID 时留空，不编造标识。ConvBKI 早期会议版与期刊扩展版合并为一条阅读线；不同 arXiv 的 EBS 与 DST 分别保留。

六维上限沿用技能：主题 35、方法 20、来源 15、研究网络 10、工程 10、归档 10。用户未指定追踪作者/机构，网络维统一记 0，因此本批可获得的最高分是 90，不重新归一化。来源分考虑正式发表与核查深度，避免只凭新预印本的大幅增益排名。

共保留 30 个去重候选，其中 9 个是既有研究入口，21 个作为本轮补充；前五从补充池中按总分筛选。既有入口单列，避免经典论文反复占满新增阅读名额。候选 CSV 的 metadata/abstract 标记只说明核查层级，不表示每篇都已阅读全文。

## 适合下一步讨论的问题

本报告建议先围绕 E²-BKI 的几何支持范围和 EvidMTL 的观测可靠度展开，而非直接重训整套网络。可以先问：受损 table/shelf 的错误来自跨面传播、同面类别歧义，还是源观测持续偏错？这三种原因需要不同修正。已有缓存可用于未来有授权的小实验，本次未运行实验。

当前不能据文献综述宣称“有界证据+质量权重+空间核”组合已具新颖性。更具体、可检验的方向是：在维持证据上限与正确新观测纠错能力的同时，限制哪些跨边界或重复支持；是否有效仍需相同前端、同核平均对照与独立场景验证。

归档验证：检查候选标识重复、六维上限和总分、前五顺序、笔记入口和本地证据链接；不涉及算法、构建、在线或硬件验收。
