# 提交前原地验证的方法与定位：第三轮文献调研（2026-11-24）

日期：2026-11-25 写成（文件名沿用指令日期 2026-11-24），Asia/Taipei。本文只做文献核对和对已有项目记录的阅读：没有运行仿真，没有运行检测器，没有改代码，没有 git 提交。仓库 `semantic_mapping` 当前分支 `g4.2/navigation-loss-control`，HEAD `5b3aa9153b63e3c4a62b5dfab9530fad38d7e318`，工作树有既有未提交改动（G4.2 进行中），本文不涉及它们。

标记沿用前两轮（[第一轮](DOG_METHOD_INNOVATION_OPTIONS_20261119.md)、[第二轮](DOG_METHOD_INNOVATION_OPTIONS_ROUND2_20261121.md)）：

- **【核】**：已对照一手来源核实，来源包括 arXiv 官方 API / 摘要页、会议官方页、本仓库已有研究文档与实验批次 README。
- **【推】**：本文基于一手来源与项目实测的判断或推断。
- **【未核实】**：没能打开一手全文或仅见检索摘要，文中显式标注。

---

## 摘要

本轮调研围绕一个核心担忧展开：**在已经否决了 10 余种常见“加复杂模块”思路（P1 层级词表、保形阈值、逐帧 SPRT、学习式门控、尺寸先验、VLM/CLIP 灰区复核、低界早停、历史帧回溯、两阶段信念等）之后，现有主方案 `Static-P0`（发现后原地用 155 词 V2 做得分差门控 + 第 4 次序统计量 + 冷却重访）会不会被审稿人看成“只针对低机位的小技巧”？** 目标投稿为普通 CCF-B/C 机器人会议或中科院 Q2 机器人期刊，初稿截止 2027 年 1 月底（约 9 周），纯仿真。

核心结论（按优先级排序）：

1. **首选（强烈推荐）：不再为闭环增加新方法，而是把论文重定位为“物理与统计边界揭示 + 最小有效机制 + 严谨负结果实证研究”，把剩余算力集中在补强证据（完成 G4.2 3b 闭环止损，视时间补强场景或类别覆盖）。** 【推】2026 年下半年新出现的多篇 ObjectNav 验证论文（CLOSER、AECNav、RefBeliefMap、OpenBelief-Nav）反而帮我们把故事讲得更清楚：主流方案默认“走近能看到更清楚”或“多帧累加/加小 VLM 复核一定更好”，而我们已有的 **G4.0 A（1,187 对 0.36 m vs. 0.88 m 几何机制）+ G4.0 B（静态 6 帧 $N_{\text{eff}}\approx 1.03$ 与低界早停误伤）+ G3.9/G4.1（留一资产 LOIO 下校准、学习门控与 CLIP 的失效）** 恰好构成了对这些隐含假设的系统性反证。对 CCF-B/C 和 Q2 期刊审稿人而言，当前最大短板不是“门控太简单”，而是闭环中的非感知执行损耗（G4.2 正在修）以及闭环仅覆盖单房屋家族两类家具。
2. **次选（2–3 天纯离线理论升级，零仿真风险）：补上“几何可观测性解析边界（M1）”与“代价敏感选择性提交边界（M3）”。** 【推】不需要重跑闭环，直接用相机高度 $h_{\text{cam}}$、垂直视场角、目标高度与距离写出“走近悖论区”的解析判据，并在已有数据上画出风险–覆盖率（Risk–Coverage）与代价敏感度曲线，把“0.36 m Go2 的经验发现”提升为“任意相机高度与误发布代价比下的通用验证决策边界”。
3. **备选（仅在 1、2 完成后有余力且先过 1 天离线证伪）：无训练 OVD 尺度去偏与负词表对比打分评测（M2）。** 【核】2026 年 7 月的 [arXiv:2607.10993](https://arxiv.org/abs/2607.10993) 直接在 YOLO-World 上证明原始置信度混杂了尺度偏差与语义偏差；结合 NegLabel（ICLR 2024）的负标签对比机制，可以在已有 V2 离线数据上 1–2 天内检验“为什么大词表 margin 比原始分或同模型复看有效”，以及是否存在无需手调 $\theta=-0.10$ 的无参对比分数。

---

## 1. 最接近的先前工作（2023–2026）

先前工作按五个主题梳理。早期经典工作（VLFM、SG-Nav、UniGoal、TriHelper、OpenFMNav、ApexNav 等）的逐行机制核对已在 [2026-11-13 调研](DOG_INNOVATION_SUFFICIENCY_RESEARCH_20261113.md) 完成，本节重点补充 **2025–2026 年最新一手文献** 并回答“是否必须作为基线对比”。

### 1.1 ObjectNav 目标验证与误检抑制

| 工作与出处 | 做法（【核】均对照 arXiv 摘要页/官方记录） | 与本方案的差异 | 是否必须作为基线对比 |
|---|---|---|---|
| **CLOSER**（Wu 等，2026-10，[arXiv:2610.28476](https://arxiv.org/abs/2610.28476)） | 将停止建模为闭环主动证据获取：微调开源 VLM 对跨帧跟踪的候选视图打标（`target`/`non-target`/`uncertain`），用嵌入多样性门选互补视角并融合；若仍不确定，用仅依赖掩码与深度的扩散策略**主动靠近候选**直到判决明确。在 Gibson/HM3D 上提升 SR +3.6、SPL +2.0。 | 依赖微调 VLM + 训练得到的扩散靠近策略，且隐含假设“靠近能获得更佳视角”。本方案无训练、无 VLM，且 G4.0 A 用 1,187 对 0.36 m vs. 0.88 m 严格配对证明：在 0.36 m 四足机位下，主动靠近至 1.0–1.5 m 会因上边截断/仰视桌底使接受率暴跌至 0%–37.9%。 | **需要机制级对比，不必整套复现。** 本项目 `near` 臂 + G4.0 A 双高度实验直接检验其“走近获益”前提；论文须明确声明 `near` 是固定距离代理臂，不是 CLOSER 完整复现。 |
| **AECNav**（Liu 等，2026-08，[arXiv:2608.10817](https://arxiv.org/abs/2608.10817)） | 无训练零样本开放词汇导航，在四足实机（约 5 Hz）上 40 次测试成功率 95%。包含证据门控感知、聚类级**对数几率（log-odds）证据合并**（将目标得分与易混干扰物分离，并把预期未检出作为负证据），以及信息增益前沿探索。 | 探索期持续用小干扰集做对数几率累加；本方案把探索小词表（9 词）与提交前大负词表（155 词）解耦，并针对静态 6 帧高度自相关（$N_{\text{eff}}\approx 1.03$）证明逐帧独立对数几率累加会误丢真目标（G4.0 B）。 | **核心机理已通过消融覆盖。** G4.0 B 的 `Naive-Frame-Accum` 已对比逐帧对数几率累加；无需移植其整套前沿探索器。 |
| **RefBeliefMap / RefBeliefNav**（Huang 等，2026-10，[arXiv:2610.15375](https://arxiv.org/abs/2610.15375)） | 同样部署在 **Unitree Go2** 上。在滑动窗口内区分目标位置信念与空间/语义证据不确定性（联合建模单观测不确定性与跨观测分歧）；当前沿分歧大时触发主动观测与 LLM/VLM 语义推理以细化信念，再统一权衡前沿与历史回访。 | 侧重全局地图级探索/回访调度且依赖 LLM/VLM；未隔离提交阶段的低机位几何截断效应，也未分析开放词汇检测器的无训练负词表门控。 | **必须引用并区分，不需作为闭环基线。** 同为 Go2 平台，审稿人极易检索到此文，需在 Related Work 清晰划界。 |
| **OpenBelief-Nav**（2026-08，Humanoids 2026，[arXiv:2608.13923](https://arxiv.org/abs/2608.13923)） | 证据保留型物体记忆：在 3D 场景图中保留观测级短语、可靠性线索与帧-掩码溯源，避免过早提交单一语义标签；在人形机器人（Unitree G1）上采用“最多两次已验证候选尝试”的纠错策略，确认成功率从 6/10 升至 8/10。 | 依赖抵达候选后的可见性与记忆一致性核验（属后置/抵近验证）；本方案在**发起接近动作之前**就地拦截误目标，避免付出约 72 s 的无效接近开销与近距截断。 | **必须引用，不需复现。** 适合在“候选级记忆与重访策略”小节对比。 |
| **ZONDA**（2026-07，[arXiv:2607.21025](https://arxiv.org/abs/2607.21025)）与 **CLUE**（2026-05，[arXiv:2605.19206](https://arxiv.org/abs/2605.19206)） | 两者均在 2026 年零样本 ObjectNav 框架中加入了多视角目标验证（ZONDA 用 VLM 交叉核验多尺度观测并在双足机器人 TITA 部署；CLUE 结合 LLM 房间/共现上下文与多视点验证）。 | 均以 VLM 多视角复核作为子模块，未单独评估无 VLM 条件下大词表对比门控与验证位置选择（原地 vs 走近）的代价–风险权衡。 | **引用定位即可，不需复现。** |
| **ApexNav**（RA-L 2025，[arXiv:2504.14478](https://arxiv.org/abs/2504.14478)） | 自适应切换语义/几何探索，并以目标为中心的语义融合长期保留目标与相似物体的多帧证据，在三个数据集上报告 FP 超过全部回合 11%。 | 用 LLM 生成相似物体并在探索中持续融合；本方案零 LLM，仅在提交前用固定通用大词表做单次原地对比判决。 | **引用并对比机制，不需移植整套探索器。** |
| **TriHelper**（IROS 2024，[arXiv:2403.15223](https://arxiv.org/abs/2403.15223)）、**SG-Nav**（NeurIPS 2024，[arXiv:2410.08189](https://arxiv.org/abs/2410.08189)）、**UniGoal**（CVPR 2025，[arXiv:2503.10630](https://arxiv.org/abs/2503.10630)）、**VLFM**（ICRA 2024，[arXiv:2312.03275](https://arxiv.org/abs/2312.03275)）、**OpenFMNav**（NAACL 2024 Findings，[arXiv:2402.10670](https://arxiv.org/abs/2402.10670)）、**BeliefMapNav**（2025，[arXiv:2506.06487](https://arxiv.org/abs/2506.06487)） | 代表 2023–2025 主流零样本 ObjectNav：多数以 Habitat 视觉前沿图/场景图为主体，通过 VLM 复核（TriHelper、BeliefMapNav）、再感知与黑名单（SG-Nav、UniGoal）抑制误检；即便加了 GPT-4o 复核，BeliefMapNav 的 FP 仍占失败 44.3%。 | 运行在 Habitat 离散/眼高机位（约 0.88 m）且高度依赖在线 VLM/LLM。 | **不需要跨仿真器移植对比。** 在 Gazebo+Nav2+FAST-LIO 四足管线上，**同管线受控消融**（`none`、`near`、同模型 V0 复看、`Naive-Frame-Accum`、低界早停、`V2+CLIP`）才是科学上严格可控的基线【推】。 |

### 1.2 开放词汇检测器（OVD）校准与负词表 / 对比词表

这一脉文献是本轮调研**最关键的新发现**，能直接把我们的“155 词 V2 得分差”从“工程经验”接到 OVD 基础理论：

- **OVD 置信度的尺度与语义结构偏差**（2026-07，ICPR Workshop 2026，[arXiv:2607.10993](https://arxiv.org/abs/2607.10993)）【核】：作者直接在 GroundingDINO、OWL-ViT 和 **YOLO-World** 上做受控实验，证明基于 CLIP 预训练的 OVD 原始置信度 $s=\cos(v,t)$ 并非可靠的定位概率，而是**尺度偏差**（scale bias，$\alpha=+0.064, r=0.579$，系统性抬高大尺寸物体分数）与**语义偏差**（semantic bias，$\beta=-0.705$，压低泛化上位词分数）的混杂体。单靠调阈值无法消除该偏差，但无参温度缩放可在不重训的情况下提升小目标 Recall@10 达 19.6%。
  - *与本方案的关系*【推】：这直接解释了为什么在低机位家具场景下，“单看 V0 原始分”或“同模型复看”会让大体积易混家具（如近距电视柜）以高置信度漏网（7/11），而引入大负词表做**同框目标与竞争类作差**，恰好在推理期抵消了一部分共享的尺度/物体性抬升！
- **NegLabel**（Jiang 等，ICLR 2024 Spotlight，[arXiv:2403.20078](https://arxiv.org/abs/2403.20078)）【核】与 **NegRefine**（Ansari 等，ICCV 2025，[CVF PDF](https://openaccess.thecvf.com/content/ICCV2025/papers/Ansari_NegRefine_Refining_Negative_Label-Based_Zero-Shot_OOD_Detection_ICCV_2025_paper.pdf)，细节【未核实全文】）：NegLabel 提出免训练后处理 OOD 检测方法，从 WordNet 等大词库中挖掘大量**负标签（negative labels）**参与评分，在多个 VLM 架构与域偏移下显著提升拒识能力。NegRefine 进一步指出负标签法的核心失效模式：当负词表中混入目标类的**下位词/子类**时，会导致大量真目标被误拒。
  - *与本方案的关系*【推】：本方案本质上是把 NegLabel 思想从“图像级分类 OOD 拒识”落到了“具身导航的提交前区域级检测拒识”，且我们第一轮和 G3.9 D 的 **P0 vs. P1 实验**独立复现了负词表下位词边界的微妙权衡——把下位词从负集挪到正集在开发集提升了召回，却在第三次留出中因跨类泛化过宽导致错发布从 4/36 升至 7/36。
- **ProCal**（Hong 等，2026-07，[arXiv:2607.01759](https://arxiv.org/abs/2607.01759)）【核】：免训练推理期候选框校准，利用冻结 VLM 同时计算“定位感知的前景分”与“背景抑制分”，抑制背景和局部残缺框的虚假新类激活（OV-LVIS 上 $AP_r +2.5$）。
- **RALF**（Kim 等，CVPR 2024，[arXiv:2404.05687](https://arxiv.org/abs/2404.05687)）与 **HCC**（Lee 等，CVPR 2026 Findings，[arXiv:2604.23344](https://arxiv.org/abs/2604.23344)）【核】：前者在训练期检索语义相近负类构造负损失，后者用类/超类/子类层级一致性校准伪标签。两者均需训练或伪标签重训，与本方案“冻结检测器、推理期零训练”的部署约束不同，不需作为基线。

### 1.3 具身智能体的选择性预测与拒识（Selective Prediction / Abstention）

- **KnowNo**（Ren 等，CoRL 2023 Oral，[arXiv:2307.01928](https://arxiv.org/abs/2307.01928)）【核】：用保形预测（conformal prediction）对齐 LLM 规划器的不确定性，让机器人“知道自己不知道”并向人求助，在满足可交换性假设下提供有限样本任务完成率保证。
- **Beyond Confidence**（IEEE COINS 2025，[arXiv:2502.07255](https://arxiv.org/abs/2502.07255)）【核】：面向相机与 LiDAR 自动驾驶感知的双阈值保形拒识框架，结合保形覆盖阈值与 ROC 优化的拒识阈值。
- **Decision-Aware Uncertainty Evaluation for VLM Early Action Anticipation**（Du 等，2026-03，[arXiv:2603.10061](https://arxiv.org/abs/2603.10061)）【核】：系统评估 VLM 在第一视角部分观测、遮挡下的校准与选择性预测失效模式，提出面向置信度门控 HRI 的评测协议。
- *与本方案的差异与启示*【推】：保形拒识依赖校准集与测试集的可交换性；本项目 G3.9 C / G4.0 B 的 **留一资产（LOIO）负结果** 实证表明，在室内 3D 家具资产有限且存在大量未触发帧（$S=-1$）的具身场景下，资产级分布偏移会直接击穿无条件分位数校准（`TVCabinet` 误接受 28/32）。这一负结果恰恰是对 KnowNo / 保形感知文献在具身检测边界上的有价值补充。

### 1.4 代价感知主动感知（Cost-Aware Active Perception）

- **Imagine then Verify / ATAP**（Cui 等，2026-09，[arXiv:2609.23504](https://arxiv.org/abs/2609.23504)）【核】：面向杂乱场景任务导向抓取的主动感知，批评传统 NBV 穷尽扫描浪费视角预算，改为仅针对不确定假设做目标化验证，将 NBV 步数减少 57% 以上。
- 结合 1.1 的 **CLOSER** 与 **RefBeliefMap**：当前主流主动感知默认“多移动一步就能换取更多信息增益（正收益）”。而我们的实验揭示了一个被忽略的**退化情形**：在低机位移动机器人上，走近不仅付出 5.5 倍时间代价（约 72 s vs. 13 s）和更高碰撞/执行中断风险，而且信息增益可能为**负**（截断与视角退化）。因此“先原地验证，不通过则延迟重访而非盲目抵近”本身就是一种代价感知的主动感知策略【推】。

### 1.5 低视角 / 足式机器人视觉感知

- **GVNav**（ICRA 2025，[arXiv:2502.19024](https://arxiv.org/abs/2502.19024)）【核】：首次明确提出四足机器人**贴地低视角（ground-level viewpoint）**与人类眼高视角/指令之间的泛化鸿沟，在仿真与四足实机上用加权历史时空上下文缓解遮挡与感知错配。
- **Co-Ego Guide Dog**（2026-03，[arXiv:2603.20121](https://arxiv.org/abs/2603.20121)）【核】：将四足贴地传感器漏看人眼高度障碍的现象定义为**视角不对称问题（viewpoint asymmetry problem）**，通过双视角融合降低碰撞。
- *与本方案的关系*【推】：虽然 AECNav、RefBeliefMap 已在 Unitree Go2 上做 ObjectNav 演示，但它们并未隔离量化“相机高度 × 观测距离”对开放词汇检测与目标验证的几何退化曲线。本项目 **G4.0 A 的 1,187 对 0.36 m vs. 0.88 m 严格配对数据** 填补了四足 ObjectNav 文献中这一具体的定量空白。

---

## 2. 可让贡献更具一般性的方法方向（严格避开已失败清单）

以下**只保留 3 个**与前两轮及 G3.9–G4.1 已失败/否决项（P1、保形阈值、逐帧 SPRT、学习式门控、尺寸先验、VLM/CLIP 复核、邻近遮挡、低界早停、历史帧回溯、两阶段信念）**机理完全不同**的轻量方向。按怀疑主义原则，每一个都给出了可在已有数据上 1–2 天跑完的**离线证伪测试**。

### 方向 M1：相机高度参数化的“几何可观测性门控”（Geometry-Aware Observability Gating）

- **核心想法（2–3 句）**：在调用 V2 验证之前，仅利用已知的相机安装高度 $h_{\text{cam}}$、垂直视场角 $\text{VFOV}$、候选距离 $d$ 以及投影框到图像上/下边缘的像素裕度（`edge_px`），解析判断当前视点是否落入“几何退化区”（如俯仰角不足导致物体上沿必然出画，或视线掠过桌面下方）。对落入几何退化区的候选，门控**拒绝执行感知拉黑（abstain from blacklisting）**，只做冷却延缓（或后退/侧移而非走近），从而把“不可验证的烂视角”与“可验证的假目标”解耦。
- **与已失败项的区别**：不是用 3D AABB 尺寸去分类真假目标（已失败的尺寸先验），也不是拟合权重（学习式门控）或低界早停，而是用**针孔相机视锥几何（零参数）**预测传感器能否看到物体的判别性结构。
- **支撑文献**：GVNav（ICRA 2025，[arXiv:2502.19024](https://arxiv.org/abs/2502.19024)）、Co-Ego（[arXiv:2603.20121](https://arxiv.org/abs/2603.20121)）、OVD 尺度/截断偏差（[arXiv:2607.10993](https://arxiv.org/abs/2607.10993)）。
- **超越“低机位小技巧”的声明**：把 Go2 在 0.36 m 下的经验现象升格为**跨平台通用几何规律**——给定任意机器人的 $h_{\text{cam}}$ 与 $\text{VFOV}$（0.36 m 四足、0.5 m 轮式、0.88 m 人形），都能解析预测“走近悖论发生区间”与“原地验证安全区间”。
- **能否在已有数据上离线测试**：**能。** G4.0 A（`height_grid` 1,187 对 0.36 m vs. 0.88 m 数据）和 G4.1 `views.jsonl`（每行已含 `box`、`edge_px`、`v2_score`、`label`）可直接验证，无需重跑仿真或检测器。
- **预计工作量**：离线公式推导与验证 **1–2 天**；若仅作为方法分析/离线拒黑机制写入论文，闭环 **0 天**；若要进闭环改冷却分支，需另加 **3–5 天**。
- **主要风险**：(1) 桌子在 0.36 m、1.5–2.5 m 处的失效主因是掠射角而非画面出框，`edge_px` 单独无法覆盖，需要引入仰角 $\phi = \text{atan2}(z_{\text{top}} - h_{\text{cam}}, d)$；(2) 现行闭环中“感知拒绝拉黑”究竟误杀了多少真目标尚需核实，若占比很小，闭环净收益会很有限。
- **证伪测试**：零拟合参数，仅用 $h_{\text{cam}}$、$\text{VFOV}$、$d$ 和 `edge_px` 划分“几何可验 vs. 几何退化”。在 G4.0 A（0.36 m 与 0.88 m 两组）和 G3.4/G3.9 C 上统计 `Static-P0` 的真目标漏拒率。**证伪条件**：若退化区内的真目标漏拒率未比可验区高出 $\ge 15$ 个百分点，或取消退化区拉黑后导致易混物在后续视点复访的误接受增加 $>5\%$，则否决。

### 方向 M2：无训练 OVD 尺度去偏与负词表分布对比打分（Training-Free Scale-Debiased / NegLabel-Style Contrastive Scoring）

- **核心想法（2–3 句）**：针对 [arXiv:2607.10993](https://arxiv.org/abs/2607.10993) 揭示的 YOLO-World 尺度偏差与语义偏差，以及 NegLabel（[arXiv:2403.20078](https://arxiv.org/abs/2403.20078)）的负标签集合评分机制，将现行经验式 `max(目标) - max(非目标) ≥ -0.10` 替换为理论驱动的无参对比分——例如比较（a）单最大值差 `max_pos - max_neg`、（b）NegLabel 风格的“目标 vs. Top-$k$ 负标签集合的 softmax/比值分”，以及（c）结合框面积的温度缩放去偏分。检验该无参分数能否在**零阈值手调（统一理论枢轴）**下同时覆盖 5 类家具与双机位高度。
- **与已失败项的区别**：不改词表上下位划分（非 P1），不拟合逻辑回归权重（非学习门控，无 LOIO 过拟合），不在小样本上估计保形分位数（非保形校准），也不引入新模型（非 CLIP/VLM），完全在已有 V2 输出上做无训练打分变换。
- **支撑文献**：OVD 尺度与语义偏差（[arXiv:2607.10993](https://arxiv.org/abs/2607.10993)）、NegLabel（ICLR 2024，[arXiv:2403.20078](https://arxiv.org/abs/2403.20078)）、ProCal（[arXiv:2607.01759](https://arxiv.org/abs/2607.01759)）。
- **超越“低机位小技巧”的声明**：把 V2 门控从“手工试出来的 `-0.10`”升级为**面向开放词汇检测器推理期校准的对比打分机制研究**，解释为什么大负词表能抵消尺度/物体性偏差。
- **能否在已有数据上离线测试**：**能。** 直接在 G3.4、G3.9 C、G4.0 A、G4.1 已归档的 V2 检测结果（及第二轮已验证单帧仅 15 ms 的 155 维稠密 logit）上离线评测。
- **预计工作量**：离线实现与 5 类 × 双高度 LOIO 评测 **1–2 天**。
- **主要风险**：NMS 后稀疏框往往只有 1–2 个重叠类，Top-$k$ 负平均可能退化为 `max`；改用 NMS 前 155 维稠密分数又可能引入背景噪声。更现实的可能是：`max_pos - max_neg` 已经和所有无参变体打平甚至更稳——果真如此，该方向应降级为“为什么简单 margin 足够好”的理论消融，而非新方法。
- **证伪测试**：在 G4.0 A（5 类 × 双高度）与 G3.9 C 上，零按资产调参，比较各无参打分在每类上的 **AUROC** 与 **TPR@5%FPR**。**证伪条件**：若没有任何无参变体在 5 类宏平均 TPR@5%FPR 上比现行 `max - max` 提升 $\ge 3$ 个百分点（且不恶化 `chair`/`table` 易混物拒识），则不替换主门控，仅保留为理论消融表。

### 方向 M3：非对称代价下的提交时机决策理论模型（Cost-Aware Selective Commit Formalization）

- **核心想法（2–3 句）**：将目标导航中的提交前验证正式建模为**非对称代价下的选择性预测 / 序贯停止问题**：误发布代价 $C_{\text{FP}}$ 远大于原地验证代价 $C_{\text{verify}}$，而抵近验证代价 $C_{\text{approach}} \approx 5.5\,C_{\text{verify}}$ 且在低机位下伴随截断损失。由此在贝叶斯风险框架下推导“原地验证支配直接提交（`none`）与走近验证（`near`）”的闭式条件，以及为何在单视点强自相关（$N_{\text{eff}}\approx 1$）与截断风险下必须采用“单侧高界提交 + 位移冷却、禁用低界永久拉黑”的非对称策略。
- **与已失败项的区别**：不是假设帧间独立的双界 SPRT，也不额外训练参数；它用决策理论把已经验证成立的 `Static-P0`、G4.0 A、G4.0 B 统合进一套可迁移的分析框架。
- **支撑文献**：KnowNo（CoRL 2023，[arXiv:2307.01928](https://arxiv.org/abs/2307.01928)）、Decision-Aware Uncertainty Evaluation（[arXiv:2603.10061](https://arxiv.org/abs/2603.10061)）、Beyond Confidence（IEEE COINS 2025，[arXiv:2502.07255](https://arxiv.org/abs/2502.07255)）。
- **超越“低机位小技巧”的声明**：把贡献表述为**具身导航提交前验证的一般决策原则**——任何满足“接近开销远高于原地复核开销”或“近距观测存在视锥退化”的移动机器人，都应按风险–覆盖率前沿与非对称代价来设计提交门控，而非盲目走近或贪心提交。
- **能否在已有数据上离线测试**：**能。** 利用已有 G3.6/G3.8/G3.9 D（及 G4.2）闭环耗时/错发布统计和 G4.0 A 双高度接受率，直接绘制 Risk–Coverage 曲线与 $C_{\text{FP}}/C_{\text{verify}}$ 策略支配相图，无需新仿真。
- **预计工作量**：**2–3 天**（公式整理 + 离线相图与灵敏度分析）。
- **主要风险**：如果只写公式却不做“跨高度/跨代价比的交叉点预测验证”，审稿人会批评为“给简单规则强行套数学包装（post-hoc math dressing）”。
- **证伪测试**：不在留出集上拟合任何参数，仅代入测得的耗时比（$T_{\text{near}}/T_{\text{static}}\approx 5.5$）与开发集/G4.0 A 观测率，预测在 $C_{\text{FP}}/C_{\text{verify}}\in[1,50]$ 范围内 `none`、`static`、`near` 的最优切换区间，并与三次留出闭环的实际期望代价对照。**证伪条件**：若理论预测的策略切换区间与留出集实测不一致，或退化为“只要 $C_{\text{FP}}>0$ 就永远选 `static`”的平凡结论，则删去冗余推导，仅保留 Risk–Coverage 实证曲线。

---

## 3. 只改定位、不加新方法的写法（Framing-Only Options）

在机器人会议与期刊中，“机制本身简单，但问题机理与实证拆解扎实”是完全可发表的成熟范式。对照同类已发表文献，有三种不新增闭环方法的写法：

### 定位 F1：物理机制发现 + 最小有效机制（“Low-Viewpoint Approach Paradox & Minimalist In-Place Verification”）
- **对标范式**：GVNav（ICRA 2025，[arXiv:2502.19024](https://arxiv.org/abs/2502.19024)）突出“四足低视角导致的泛化鸿沟”；[arXiv:2607.10993](https://arxiv.org/abs/2607.10993) 突出“基础模型 OVD 置信度的结构性偏差”。
- **核心叙事**：贡献 1 是发现并定量证明**四足低机位走近悖论**（G4.0 A 1,187 对 0.36 m vs. 0.88 m 数据）与**静态多帧强自相关**（G4.0 B $N_{\text{eff}}\approx 1.03$）；贡献 2 是给出顺应这两条物理/统计约束的**零训练、零 VLM 最小原地验证机制**（`Static-P0`），并证明其在三次独立留出闭环中将错发布从 20/36 压至 4/36 且耗时仅为走近验证的 1/5.5；贡献 3 是系统报告 4 类常见增强手段（层级词表 P1、LOIO 保形/学习门控、低界早停、灰区 CLIP）为何失效。
- **审稿人期望的证据**：
  1. 因果干净的双高度几何对照（**已有** G4.0 A）；
  2. 闭环中非感知执行故障不能掩盖主结论（**G4.2 正在补齐**，非常重要）；
  3. 明确界定仿真范围，并坦诚说明单房屋家族与两类闭环目标的边界（若时间允许，G4.2 后补一小组第 3 类闭环或第二个独立场景会大幅加分）。

### 定位 F2：选择性预测与代价敏感提交评测（“Decision-Aware Commit-Time Verification”）
- **对标范式**：[arXiv:2603.10061](https://arxiv.org/abs/2603.10061)（面向置信度门控 HRI 的不确定性与选择性预测系统评测）；KnowNo（CoRL 2023，[arXiv:2307.01928](https://arxiv.org/abs/2307.01928)）。
- **核心叙事**：不把 ObjectNav 成功率（SR）当唯一指标，而是把“提交前拒识”视为选择性预测问题，系统评估 `none`、`static`、`near`、同模型复看、`V2+CLIP` 在 **WPR（错发布率）– 覆盖率/成功率 – 验证耗时** 三维前沿上的权衡，说明为何“宁可不发布/延迟重访，也不错发布”在真实机器人任务中更具操作意义。
- **审稿人期望的证据**：标准选择性预测指标（Risk–Coverage 曲线、AURC、固定 FPR 下的召回率）、验证延迟与显存对比（**G4.1 已有**精确计时与显存表），以及不同 $C_{\text{FP}}$ 下的期望代价分析。

### 定位 F3：实证研究与失败归因审计（“An Empirical Study of What Breaks and What Works in Commit-Time Verification”）
- **对标范式**：Gervet 等（*Science Robotics* 2023，[arXiv:2212.00922](https://arxiv.org/abs/2212.00922)）的仿真–真实失败归因；EffiNav（[arXiv:2606.18634](https://arxiv.org/abs/2606.18634)）的大规模回合失败分解。
- **核心叙事**：把本项目过去数月按预注册协议做的所有正负对照（包括 10 余项被证伪的设计）直接作为核心资产——给社区一份**“开放词汇四足导航提交前验证的设计空间实证审计”**：哪些直觉看似合理但在留一资产/低机位下会失效（走近看清、逐帧累加、下位词并入、保形/逻辑回归校准、小 CLIP 灰区补救、低界早停），哪些最小设计能稳定过关。
- **审稿人期望的证据**：严格的防泄漏划分与预注册记录（**已有**三次独立留出 + LOIO 协议）、完整的端到端失败分类表（**G4.2 将提供干净版本**）、开源可复现脚本与评测清单。

---

## 4. 排序推荐（Top 3）与诚实判断

综合 **2027 年 1 月底初稿截止（约 9 周）**、**纯仿真条件**、**CCF-B/C 会议或 Q2 期刊定位**，以及**已连续证伪 10 余种复杂改动的客观事实**，给出如下诚实排序：

| 排名 | 方案 | 预计耗时 | 推荐理由与诚实评估 |
|---|---|---|---|
| **第 1 名（强烈推荐）** | **不加新闭环方法；采用“F1（物理/统计边界 + 最小机制）+ F3（实证负结果审计）”复合定位，把剩余实验算力全投在补强证据** | G4.2 3b 完成后即可进入写作；若有余力可补 1 个独立场景或第 3 类闭环（1–2 周） | **最务实、过稿概率最高。** 10 余次严谨证伪本身已经说明：`Static-P0` 接近当前无训练、无重型 VLM 管线的实测上限。此时再强行发明一个新闭环模块，大概率重演“开发集涨一点、留出/LOIO 退化”的循环，还拖垮写作进度。相反，G4.2 修完转向中止与接近损失后，如果 `static` 在保持错发布暴降的同时，闭环成功率能更干净地拉开或至少不再被 199 次 Nav2 故障污染，配合 G4.0 A（1,187 对双高度）+ G4.0 B（$N_{\text{eff}}\approx 1.03$）+ G3.9/G4.1 负结果，论文的**机理深度与实证诚实度**完全够得上 CCF-B/C 会议或 Q2 期刊。 |
| **第 2 名（强烈建议顺手做，纯离线加分项）** | **M1（几何可观测性解析边界）+ M3（代价敏感 Risk–Coverage 与策略相图）纯离线理论升级** | **2–4 天**（纯离线数学 + Python 画图，0 仿真回合） | **直接化解“只是低机位小技巧”质疑的最高性价比手段。** 把 G4.0 A 的 0.36 m vs. 0.88 m 数据接到相机高度 $h_{\text{cam}}$ 与视锥几何的解析判据上，并补上选择性预测的 Risk–Coverage 曲线与代价敏感相图，能让 Method 与 Analysis 从“经验描述”上升到“跨相机高度、跨代价比的一般规律”，且完全不威胁 1 月底截止期。 |
| **第 3 名（可选，先做 1 天离线证伪）** | **M2（基于 arXiv:2607.10993 / NegLabel 的无训练 OVD 对比打分离线评测）** | **1–2 天**（仅在已有 V2 离线数据上跑，过门槛再考虑是否写入） | **有真实文献立足点，但不必强求取代主门控。** 若能找到比 `max-max` 更优的无参对比分（无需手调 $\theta=-0.10$），是真方法增益；即使打平，也能用 1 张表把我们的大词表 margin 严密地挂靠到 2024–2026 年 OVD 校准理论（NegLabel、Scale-Bias）上，显著增强 Related Work 与 Method 的学术纵深。 |

**不建议做的事（明确止损）**：
- 不要再尝试给闭环叠加新的启发式过滤规则、小 VLM 级联或微调分类器——过去两轮与 G4.1 已证明在有限 3D 资产的 LOIO 协议下它们几乎必过拟合。
- 不要试图把 Habitat 生态的 LLM/VLM 大框架（CLOSER、SG-Nav、UniGoal）硬移植到 Gazebo+Nav2+FAST-LIO 上做跨系统刷榜；坚持**同管线受控消融 + 物理机理对比**，既诚实又符合机器人期刊审稿规范。

---

## 5. 局限与未核实项

1. **未核实全文的条目**：`NegRefine`（ICCV 2025，[CVF PDF](https://openaccess.thecvf.com/content/ICCV2025/papers/Ansari_NegRefine_Refining_Negative_Label-Based_Zero-Shot_OOD_Detection_ICCV_2025_paper.pdf)）仅核对了 CVF 检索摘要与链接，未下载解析其 PDF 全文；引用其具体算法细节前需打开 PDF 核对。其余 20 余篇 arXiv 论文均已通过 `export.arxiv.org` 官方 API 核实标题、日期、会议备注与完整摘要（【核】），但未逐篇下载 PDF 核对正文公式与附录表格。
2. **本轮未做新的离线计算**：M1、M2、M3 的证伪测试均为设计方案，尚未在 `views.jsonl` 或 `height_grid` 上运行脚本验证。
3. **闭环泛化边界仍存在**：即使 G4.2 3b 顺利完成，当前闭环实验仍限于 AWS Small House 房屋家族的 `chair` 与 `table` 两类目标（5 类泛化为离线受控/重投影评测），且无实机闭环。这在投稿 Q2 期刊或 CCF-B/C 会议时属于审稿人必然追问的局限，应在 Limitations 中主动坦承，或在 G4.2 结束后评估是否有 1–2 周余力补测第 3 类闭环或第二个独立 Gazebo 室内场景。

---

## 参考文献（一手来源链接）

1. Wu, P., Jiang, M., Hu, Y., et al. (2026). *CLOSER: Evidence-Aware Active Visual Verification for Embodied Object-Goal Navigation*. arXiv:2610.28476. https://arxiv.org/abs/2610.28476 【核】
2. Huang, J., Huang, J., Peng, Y., et al. (2026). *Have You Seen It Clearly? Uncertainty-Guided Belief Refinement for Zero-Shot Object Navigation* (RefBeliefMap / RefBeliefNav). arXiv:2610.15375. https://arxiv.org/abs/2610.15375 【核】
3. Liu, G., Ling, S., Liu, R., Gong, Z., & Hu, J. (2026). *AECNav: Active Evidence Consolidation for Efficient Zero-Shot Open-Vocabulary Object Navigation*. arXiv:2608.10817. https://arxiv.org/abs/2608.10817 【核】
4. *OpenBelief-Nav: Evidence-Preserving Object Memory for Open-Vocabulary Language-Guided Navigation* (2026). IEEE-RAS Humanoids 2026 / arXiv:2608.13923. https://arxiv.org/abs/2608.13923 【核】
5. Liang, S., Liao, X., & Zhang, S. (2026). *ZONDA: Zero-shot Object Navigation with Dynamic Avoidance in Multi-floor Environments*. arXiv:2607.21025. https://arxiv.org/abs/2607.21025 【核】
6. Kim, T., Choi, A. J., Hong, D., & Myung, H. (2026). *CLUE: Adaptively Prioritized Contextual Cues by Leveraging a Unified Semantic Map for Effective Zero-Shot Object-Goal Navigation*. arXiv:2605.19206. https://arxiv.org/abs/2605.19206 【核】
7. Yin, Z., & Ma, B. J. (2026). *EffiNav: Fusing Depth and Vision-Language for Efficient Object Goal Navigation*. arXiv:2606.18634. https://arxiv.org/abs/2606.18634 【核】
8. Zhang, M., et al. (2025). *ApexNav: An Adaptive Exploration Strategy for Zero-Shot Object Navigation with Target-centric Semantic Fusion*. IEEE RA-L 2025 / arXiv:2504.14478. https://arxiv.org/abs/2504.14478 【核】
9. Yin, H., Xu, X., Wu, Z., Zhou, J., & Lu, J. (2025). *UniGoal: Towards Universal Zero-shot Goal-oriented Navigation*. CVPR 2025 / arXiv:2503.10630. https://arxiv.org/abs/2503.10630 【核】
10. Yin, H., Xu, X., Wu, Z., Zhou, J., & Lu, J. (2024). *SG-Nav: Online 3D Scene Graph Prompting for LLM-based Zero-shot Object Navigation*. NeurIPS 2024 / arXiv:2410.08189. https://arxiv.org/abs/2410.08189 【核】
11. Zhang, L., et al. (2024). *TriHelper: Zero-Shot Object Navigation with Dynamic Assistance*. IROS 2024 / arXiv:2403.15223. https://arxiv.org/abs/2403.15223 【核】
12. Yokoyama, N., Ha, S., Batra, D., Wang, J., & Bucher, B. (2024). *VLFM: Vision-Language Frontier Maps for Zero-Shot Semantic Navigation*. ICRA 2024 / arXiv:2312.03275. https://arxiv.org/abs/2312.03275 【核】
13. Kuang, Y., Lin, H., & Jiang, M. (2024). *OpenFMNav: Towards Open-Set Zero-Shot Object Navigation via Vision-Language Foundation Models*. NAACL 2024 Findings / arXiv:2402.10670. https://arxiv.org/abs/2402.10670 【核】
14. *BeliefMapNav: 3D Voxel-Based Belief Map for Zero-Shot Object Navigation* (2025). arXiv:2506.06487. https://arxiv.org/abs/2506.06487 【核】
15. *Confidence Scores in Open-Vocabulary Detection Are a Biased Mixture of Scale and Semantics* (2026). ICPR Workshop 2026 (FMVA) / arXiv:2607.10993. https://arxiv.org/abs/2607.10993 【核】
16. Hong, J.-R., Kim, H.-J., & Lee, S.-W. (2026). *ProCal: Inference-Time Proposal Calibration for Open-Vocabulary Object Detection*. arXiv:2607.01759. https://arxiv.org/abs/2607.01759 【核】
17. Lee, S., Lee, G., Park, H., & Ham, B. (2026). *Exploring Hierarchical Consistency and Unbiased Objectness for Open-Vocabulary Object Detection* (HCC). CVPR 2026 Findings / arXiv:2604.23344. https://arxiv.org/abs/2604.23344 【核】
18. Jiang, X., Liu, F., Fang, Z., et al. (2024). *Negative Label Guided OOD Detection with Pretrained Vision-Language Models* (NegLabel). ICLR 2024 Spotlight / arXiv:2403.20078. https://arxiv.org/abs/2403.20078 【核】
19. Ansari, A., Wang, K., & Xiong, P. (2025). *NegRefine: Refining Negative Label-Based Zero-Shot OOD Detection*. ICCV 2025. https://openaccess.thecvf.com/content/ICCV2025/papers/Ansari_NegRefine_Refining_Negative_Label-Based_Zero-Shot_OOD_Detection_ICCV_2025_paper.pdf 【未核实全文】
20. Kim, J., Cho, E., Kim, S., & Kim, H. J. (2024). *Retrieval-Augmented Open-Vocabulary Object Detection* (RALF). CVPR 2024 / arXiv:2404.05687. https://arxiv.org/abs/2404.05687 【核】
21. Ren, A. Z., Dixit, A., Bodrova, A., et al. (2023). *Robots That Ask For Help: Uncertainty Alignment for Large Language Model Planners* (KnowNo). CoRL 2023 Oral / arXiv:2307.01928. https://arxiv.org/abs/2307.01928 【核】
22. *Beyond Confidence: Adaptive Abstention in Dual-Threshold Conformal Prediction for Autonomous System Perception* (2025). IEEE COINS 2025 / arXiv:2502.07255. https://arxiv.org/abs/2502.07255 【核】
23. Du, Z., Bowman, M., Zheng, Q., & Zhang, X. (2026). *Decision-Aware Uncertainty Evaluation of Vision-Language Model-Based Early Action Anticipation for Human-Robot Interaction*. arXiv:2603.10061. https://arxiv.org/abs/2603.10061 【核】
24. Cui, J., Liu, X., Han, F., et al. (2026). *Imagine then Verify: Affordance-Targeted Active Perception for Task-Oriented Grasping in Cluttered Scenes* (ATAP). arXiv:2609.23504. https://arxiv.org/abs/2609.23504 【核】
25. *Ground-level Viewpoint Vision-and-Language Navigation in Continuous Environments* (GVNav) (2025). ICRA 2025 / arXiv:2502.19024. https://arxiv.org/abs/2502.19024 【核】
26. *Not an Obstacle for Dog, but a Hazard for Human: A Co-Ego Navigation System for Guide Dog Robots* (2026). arXiv:2603.20121. https://arxiv.org/abs/2603.20121 【核】
27. Gervet, T., Chintala, S., Batra, D., Malik, J., & Chaplot, D. S. (2023). *Navigating to Objects in the Real World*. Science Robotics / arXiv:2212.00922. https://arxiv.org/abs/2212.00922 【核】
