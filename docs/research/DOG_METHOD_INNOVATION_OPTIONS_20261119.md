# 提交前原地验证之上的方法层面候选创新：调研与可行性（2026-11-19）

日期：2026-11-19，Asia/Taipei。本文只做文献核对和本地记录的离线统计：没有运行仿真，没有运行检测器，也没有改代码。仓库 `semantic_mapping` 在分支 `g3-verify`，HEAD 为 `4910472fc461231aff08f0456071bc4c1f4714f2`，工作树里已有 40 条未提交改动，本文不涉及它们。

标记沿用 [DOG_INNOVATION_SUFFICIENCY_RESEARCH_20261113.md](DOG_INNOVATION_SUFFICIENCY_RESEARCH_20261113.md)：**【核】** 表示已对照一手来源核实，来源包括 arXiv 摘要页或 HTML 全文、官方仓库 README、本仓库代码和批次 CSV/JSONL；**【推】** 是本文的推断；**【未核实】** 是没能查到一手来源的内容。已有先前工作（SG-Nav、UniGoal、ApexNav、AECNav、RTNav、ZONDA、RefBeliefNav 等）的对照不再重复，见上述文档第 1 节。

> **诚实约束提醒（必须先读）**：本文第 3 节的离线重放已经在 G3.6 第一次留出和 G3.8 第二次留出上**看过**替代规则的结果。因此，凡是由这些数字启发的新规则，**都不能再拿这两次留出作为独立检验**。论文要么把它们写成事后分析，要么换一批从未看过的数据（新种子或新布局 v7–v9）作第三次留出。见第 5 节。

## 摘要

1. **首选：层级一致的验证词表划分（taxonomy-consistent hypothesis partition）。**【核】现行门控把 V2 词表中没有映射到查询组的所有标签都当作"非目标"。这些标签包括查询的**下位词**：`coffee table, cocktail table`、`pool table…`、`armchair`、`swivel chair`（`verification.py` L13–14 的 `CLASSES` 只映射了 5 个词）。在闭环的真目标拒绝帧中，排名第一的竞争标签是 `coffee table, cocktail table`，共 143 帧（table 查询）；`armchair` 有 48 帧（chair 查询）。按上下位关系把下位词并入目标组后，离线重放结果为：开发集 static 真目标接受 36/59→49/59，易混家具 1/15→1/15；G3.4 B 中真目标 53/88→60/88，易混家具 0/11→0/11。改动只涉及标签分组，不需要重跑检测器，而且重放能**逐视点精确复现**原判定（442/442）。最接近的先前工作是 CHiLS（ICML 2023）和 SHiNe（CVPR 2024），但它们用层级来提升分类和检测，没有用在"目标 vs 竞争"的拒识门控上。【推】这一点的风险是容易被看成修 bug，需要把它包装成一条通用原则，并配上自动构建方法和消融。
2. **备选：带有限样本保证的门控阈值校准（split conformal / Neyman–Pearson，按距离分层）。**【核】"≥4/6 帧 ACCEPT"等价于"6 帧 margin 的第 4 大值 ≥ θ"，因此 θ 可以直接用保形分位数来定。用开发集中 30 个易混家具视点，在 α=0.1 下得到的阈值是 **−0.093**，与人工选的 θ=−0.10 几乎一致，可以作为事后依据。但**开发集只有 1 个易混家具实例**（原场景的 TVCabinet_01_001），按距离分层后 ≥3 m 的阈值在留出集上失效：易混家具接受 10/32。要得到真正的保证，必须先补一批包含多个易混实例的校准数据。
3. **不推荐**：(a) 逐帧序贯检验（SPRT/贝叶斯早停）。同一视点 6 帧的 margin 组内相关约 0.95，6 帧在仿真时间上只跨 0.67 s（中位数），相当于 1 个有效样本，独立性假设不成立，节省的时间不到 1 s，而单次验证约 13 s。(d) 机会式推迟验证：数据中的"可靠区间"就是"不在 3 m 内验证"，这本身就是现在的主线，而推迟带来的收益必须靠闭环来证明。(c) 自适应词表、(e) 历史帧回溯验证：可行，但需要重跑检测器，或者补充闭环记录，文献上也更拥挤，作为后续工作。

---

## 1. 候选总表

| # | 候选 | 一句话 | 最接近的先前工作（【核】） | 差异是否真实 | 能否只用已有记录离线验证 | 新实验量 | 对 2027-01 的风险 |
|---|---|---|---|---|---|---|---|
| **C1** | 层级一致的验证词表划分 | 把查询的同义词和下位词并入目标组，只用"非上下位的同级易混物"作对比 | CHiLS（子类→父类映射，分类）；SHiNe（层级融合分类器，OVD）；Lee 等 HCC（CVPR 2026 Findings，层级一致性校准伪标签）；ApexNav/AECNav（LLM 生成易混类） | **部分真实**：层级用于"拒识门控的竞争集合定义"，以及"验证专用大词表中的下位词污染"，这两点在上述工作中都没有出现【推】 | **能**：V2 逐帧检测结果全部保留，改分组后可以精确重算 | 离线 0 回合；第三次留出建议做闭环，static P0 对 P1 共约 72 回合 | 低 |
| **C2** | 保形/NP 校准门控 + 距离分层 | 用开发集负样本的保形分位数定 θ，给出"单次验证错接受率 ≤ α"的有限样本保证；按距离分层（Mondrian） | KnowNo（CoRL 2023）；Explore-until-Confident（RSS 2024，保形决定何时停止探索）；CPNav（arXiv 2611.10366，校准动作分数）；CovNav（arXiv 2610.27677）；Andéol 等（保形目标检测） | **真实但窄**：ObjectNav 中还没有找到把保形用在"提交/停止的检测门控"上的工作；CPNav 校准的是动作，不是目标确认 | **部分**：能算，但开发集只有 1 个易混实例，保证在留出集上不成立 | 补 6–10 个易混实例的受控视点采集（G3.4 B 式，非闭环），约 1–2 天 | 中 |
| C3 | 自适应/场景相关的对比词表 | 按查询自动生成对比词（CLIP 文本近邻、实例图共检、LLM），替代固定的 155 词 | ApexNav、AECNav（LLM 易混词，全程开启）；RTNav（固定 399 词）；NegLabel（ICLR 2024，从语料挖负标签做 OOD） | 弱：只差在"来源"和"只在验证步开启" | **能，但要重跑 V2**：RGB 全部保留；YOLO-World 的分数依赖词表 | GPU 离线重跑约 6k 帧 | 中 |
| C4 | 序贯/贝叶斯证据累积替代 4/6 | SPRT 或 Beta-Bernoulli 早停 | Wald SPRT【未核实原文】；跨时间累积的有 AECNav（log-odds）、SG-Nav（累加到阈值） | 逐帧版本不成立；跨视点版本与 AECNav/SG-Nav 重合 | 能算，但结论是负面的 | — | 不建议 |
| C5 | 低视角可靠性模型 + 机会式验证 | 用 P(正确 | 距离, 框尺寸, 截断) 决定立即验证还是等路径经过可靠区间再验证 | RefBeliefNav（[0.5,3] m 主动视点）；PInVerify；He 2026（检测置信反映"存在"而非可见性） | 中：可靠性模型在四足低视角上算新，但"推迟"策略要闭环才能证明 | 部分：G2h/G3.4 B 可以拟合模型 | 闭环约 108 回合以上 | 高 |
| C6 | 历史帧回溯验证（多视角一致性） | 对候选实例在探索中已经出现过的关键帧懒惰地跑 V2，用视角真正独立的证据来判定，不停车 | ZONDA（观测缓冲 + VLM）；DRIVE-Nav（代表视图 + 跨帧验证）；AECNav | 中 | **不能**：`frames.jsonl` 没有逐帧相机位姿，也没有 rosbag | 改记录后闭环约 72 回合以上 | 高 |

---

## 2. 本地数据可行性核查（【核】，全部来自本地文件）

### 2.1 现有记录保留了什么

| 内容 | 位置 | 数量 | 用途 |
|---|---|---|---|
| 逐视点、逐帧 margin 和帧判定 | `20261117_G3.6_正式闭环/scores/verifications.csv`（588 行）；`20261118_G3.8_修正与第二次留出/formal/scores/verifications.csv`（653 行） | 合计 1241 个视点，其中 `detail=frame_verdict` 有 514 个，6 帧 margin 全有的 360 个 | C2、C4 |
| **完整的 V2 逐帧检测**（框、分数、标签，conf≥0.25）、V0 候选框、投影框 | 每个回合的 `run/record_dir/verify.jsonl`（`detector.py` L237–238 写入） | G3.6 有 113 个文件，G3.8 有 114 个 | C1 可以**精确**重算；C2 |
| 全部 RGB（JPEG q85）与 V0 检测 | `run/record_dir/rgb/*.jpg`、`frames.jsonl`（`detector.py` L196–202，所有臂都记录） | G3.6 有 55,732 张，G3.8 有 53,778 张（original 19,471、v4 11,600、v5 12,915、v6 9,792） | C3 可以重跑检测器 |
| 逐帧相机位姿 | **没有**。`frames.jsonl` 只有 `stamp_ns/rgb/detections/v0_ms`；`ros_logs` 中没有位姿轨迹，也没有 rosbag | — | C6 离线不可行 |
| G3.4 B 发现位姿受控对比 | `20261115_G3.4_发现位姿受控对比/`：`viewpoint_evidence.jsonl`（543 个视点）、`pred/{first,second}_{V0,V2}.jsonl`（V2 共 2910 帧）、`frames/*.png`（2910 张）、`ablation/` | 121 个事件：真目标 88、易混家具 11、其他 22 | C1、C2 的开发集 |
| G2h 高度 × 距离扫描 | `20261114_G2h_相机高度距离扫描/gate.csv`（1640 行）、`visibility.csv`（820 行，含框面积、四边截断、竖直可见比例） | — | C5 |
| 检测器权重与 V2 词表 | `/home/yk/ws/.cache/ultralytics/yolov8l-worldv2.pt`；`config/benchmark/small_house_g3_v2_20261114.json`（155 词，由 `launch/ovn_sim.launch.py` L56–59 指定） | GPU 为 RTX 5070 Laptop，8 GB | C3 |

### 2.2 关键统计

以下数据由临时脚本 `/tmp/dogres/{pool,part2,part2_ade,g34,g34_ade,conf}.py` 计算，这些脚本不在仓库内。

**真值分组口径**：查询类别从 `case_id` 中读取（含 `table_rule` 的为 table，否则为 chair）。`nearest_gt_class` 等于查询类且 `nearest_gt_distance_xy_m ≤ 1.5` 记为 target；table 查询且最近真值是 cabinet（≤1.5 m）记为 confuser；其余记为 other。

1. **6 帧几乎是同一个样本。**
   - 360 个完整视点中，组内 margin 标准差中位数为 0.031（90% 分位 0.173），视点均值之间的标准差为 0.419，组内相关约 **0.95**。
   - static 视点的 6 帧在仿真时间上的跨度中位数为 **0.67 s**（90% 分位 1.10 s，n=192）；static 的 `frame_verdict` 视点总耗时中位数为 3.2 s，153/188 跳过了转身。
   - 514 个视点中，只有 71 个同时含 ACCEPT 帧和 REJECT 帧；全 ACCEPT 的 178 个，全 REJECT 的 105 个。
   - → 多数投票实际是在"θ 附近抖动时去抖"。逐帧 SPRT 的独立性前提不成立（C4 否决）。
2. **易混家具的误接受集中在 3 m 以内。**
   - 所有臂合计，易混家具视点的 ACCEPT 数：<2 m 为 11/36，2–3 m 为 2/7，3–4 m 为 0/35，4–6 m 为 0/5。
   - 逐例看，13 次易混家具 ACCEPT 中，near 有 9 次（1.63–1.78 m），static 有 3 次（1.45、2.47、2.93 m）。
   - 与 G3.4 B 一致：易混家具都是在 4 m 以内被发现的。→ C5 的"可靠性模型"实际上会退化成"3 m 以内不可靠"。
3. **真目标被拒，主要原因是竞争标签里混入了下位词和背景类。**
   - table 查询：`coffee table, cocktail table` 143 帧，`floor, flooring` 74 帧，`base, pedestal, stand` 11 帧，`buffet, counter, sideboard` 9 帧。
   - chair 查询：`step, stair` 55 帧，`armchair` 48 帧，`floor` 15 帧，`stool` 14 帧。
   - 负样本被拒时的主竞争标签是 `buffet, counter, sideboard`，249 帧，说明真正起区分作用的是"同级易混物"。
4. **C1 离线重放**（P0 为现行；P1 = P0 加上 `coffee table, cocktail table`、`pool table…` 并入 table，`armchair`、`swivel chair` 并入 chair）：

   | 数据 | 组 | P0 ACCEPT | P1 ACCEPT |
   |---|---|---|---|
   | G3.4 B static（开发，事件级） | 真目标 | 53/88 | **60/88** |
   | 〃 | 易混家具 | 0/11 | 0/11 |
   | 〃 | 其他 | 10/22 | 11/22 |
   | 闭环开发集 static（G3.6+G3.8 original，视点级） | 真目标 | 36/59 | **49/59** |
   | 〃 | 易混家具 | 1/15 | 1/15 |
   | 闭环留出 static（v4–v6，视点级，**已看过，不能再作检验**） | 真目标 | 66/94 | 77/94 |
   | 〃 | 易混家具 | 2/39 | 3/39 |
   | 闭环留出 near | 易混家具 | 8/22 | 8/22 |

   - P0 重放与归档判定**完全一致**：闭环 442/442 个视点；G3.4 B 的 53/88、0/11、10/22 与 `ablation_summary.csv` 中 majority 一行一致。
   - 另有 72 个 `frame_verdict` 视点没能按 (world, case, request_id, 序号) 对上，原因【未核实】。
   - 另试了"再忽略 ADE 中标为 Stuff=1 的类"（依据 ADE `objectInfo150.csv` 的 Stuff 列，共 30 个词，包括 floor/wall/ceiling）。真目标的增益很小（开发 49→50），留出集易混家具却从 3 升到 5/39：地面框反而在帮助拒绝电视柜。**因此不建议忽略背景类。**
5. **"其他"组的标签有噪声。**
   - static 中 ACCEPT 的"其他"视点里，有 29 个是"table 查询，但最近真值是 chair"。距离多为 0 或约 1.15 m，很可能是餐桌周围椅子的 LiDAR 质心落点问题（G3.2 已记录过中心匹配串框）。
   - 用"其他"作负样本做校准时，阈值会被推高到 0.44，真目标的接受率会被拉到 27/101。**任何校准都必须先按 G3.2 的方式，用截图核实待验框属于哪个物体，重新标注负样本。**
6. **C2 保形草算**（统计量为每个视点 6 帧 margin 的第 4 大值；NO_MATCH/NONE 帧记为 −1）：
   - 只用开发集易混家具作校准（n=30 个视点，**唯一实例 1 个**）：α=0.1 时阈值为 −0.093，留出 static 真目标 66/101、易混家具 2/51；α=0.05 时阈值为 0.005，真目标降到 46/101，易混家具 0/51。
   - 按距离分层（全部臂）：<3 m 时阈值为 0.005（n=16），留出易混家具从 10/43 降到 2/43，真目标 27→26/51；**≥3 m 时阈值为 −0.589（n=14），留出易混家具 10/32 被接受，失效**。
   - 原因【推】：开发集的 ≥3 m 易混样本全部来自同一个电视柜的少数方向，分布很窄，变体中的新实例不满足可交换性。

### 2.3 数据划分（防泄漏）

| 集合 | 来源 | 状态 |
|---|---|---|
| 开发 | 原场景的 G2e、G2h、G3.4 B、G3.5 C，以及 G3.6/G3.8 的 original 回合 | 可以用来定参数 |
| 留出 1 | G3.6 v4–v6，种子 7/17/27 | 已用于主结果；**本文已在其上看过 P1** |
| 留出 2 | G3.8 v4–v6，种子 37/47/57 | 同上 |
| 留出 3（建议新建） | v4–v6 新种子（如 67/77/87），或新布局 v7–v9 | 任何新方法的唯一合法检验集 |

另外，C2 的校准集**不能**只用原场景，否则只有 1 个易混实例。建议另建"校准布局"c1–c3：沿用 G3.5 的流程，放入不同的易混家具，但不和 v4–v6 及留出 3 重复，只做受控视点采集。

---

## 3. 逐项评估

### C1 层级一致的验证词表划分【首选】

**方法**：给定查询词 q 和验证词表 W，把 W 自动划成三部分。

- **P(q)**：q 自身、同义词和下位词，即在 WordNet 中位于 q 的下位闭包内。ADE20K-150 的类名本身就是 WordNet 词条的同义词集合，见 `objectInfo150.csv`。
- **C(q)**：与 q 共享直接上位、但不是 q 下位的同级物，即易混物。
- **B(q)**：其余词。

margin 定义为 `max score(P) − max score(C ∪ B)`；也可以只用 C，作为消融。规则在开发集上冻结，与 τ、θ、4/6 一起预注册。

**先前工作【核】**：

| 工作 | 做法 | 与 C1 的关系 |
|---|---|---|
| CHiLS（Novack 等，ICML 2023，[arXiv 2302.02551](https://arxiv.org/abs/2302.02551)） | 给每个类生成子类（用已有层级或 GPT-3），用子类做零样本分类，再映射回父类 | 同样用了"子类→父类"的映射，但用于提升分类精度，不用于拒识 |
| SHiNe（Liu 等，CVPR 2024 highlight，[arXiv 2405.10053](https://arxiv.org/abs/2405.10053)） | 从层级中检索上/下位类，融合成"nexus"分类器向量，提升 OVD 在不同粒度词表上的稳健性 | 改的是分类器权重；C1 不改模型，只改判决集合【推】 |
| Lee 等 HCC（CVPR 2026 Findings，[arXiv 2604.23344](https://arxiv.org/abs/2604.23344)） | 用类、超类、子类三个层级的一致性校准伪标签置信 | 摘要未核读，结论来自检索摘要【未核实细节】 |
| ApexNav / AECNav | LLM 生成易混类列表 | 没有处理"大词表中的下位词污染"；AECNav 只有 3 个 confuser，不会遇到这个问题【推】 |
| RTNav | 目标别名 + 399 类固定词表 | 别名机制与 P(q) 相近；是否处理下位词【未核实】 |

**差异是否真实**：【推】"按需开启的大词表中混入查询的下位词，导致对比门控系统性拒真"，以及"用层级划分修复它"，在上述工作中没有出现，所以差异真实但窄。本项目的数据给出了具体量级（第 2.2 节第 3、4 条）。要成为方法贡献，需要写成一般原则："对比式验证的竞争集合必须与查询的语义层级一致"，并给出自动构建方式和三种划分的消融：P0 全竞争、P1 层级划分、P1 中只用 C(q)。

**开源可借鉴**：

- CHiLS 代码，地址在论文摘要页中给出【核：摘要页有代码说明】，仓库内容未读。
- ADE 层级与 Stuff 标注：[CSAILVision/sceneparsing `objectInfo150.csv`](https://raw.githubusercontent.com/CSAILVision/sceneparsing/master/objectInfo150.csv)【核】。
- WordNet 可以用 NLTK 的 `wordnet` 语料。本机没有安装 nltk，WordNet 网页版也无法访问，所以**下面这些具体上下位关系都【未核实】**：`armchair→chair`、`coffee_table→table`、`sideboard` 是否属于 table、`counter` 是否为 table 的下位。其中 `counter` 尤其关键：它若在 WordNet 中是 table 的下位，自动划分就会把 `counter` 当作目标组。所以划分规则必须事先写定，例如"只取 q 的 WordNet 下位闭包，与 ADE 类名的首个同义词对齐"，然后人工逐词审阅结果，审阅时不看数据。

**可行性**：离线完全可行。只改 `verification.py` 的 `CLASSES` 分组，`verify.jsonl` 中已有全部 V2 检测，重放已证明可以精确复现。闭环成功率和错发布率不能离线得到：接受更多真目标会改变后续轨迹。

**最小实验**：

1. 离线：用开发集和 G3.4 B 冻结规则，报告 P0、P1、只用 C(q) 三种划分的视点级接受率。
2. 第三次留出闭环：static-P0 与 static-P1 同种子，v4–v6 × 3 种子 × 4 起点 = 72 回合。按 G3.8 的节奏（168 回合用了约 21 小时）估算，约 9–10 小时。none 与 near 沿用已有结果，但要注明种子不同；如果要做严格配对，再加 none 36 回合。

**能写成的贡献句**：

> "We identify that contrastive commit verification with a generic large vocabulary systematically rejects true goals because the vocabulary contains hyponyms of the query; partitioning the verification vocabulary consistently with the lexical hierarchy raises true-goal acceptance from 61% to 83% (dev) without increasing confuser acceptance."

数字要在第三次留出上重新给出。

**主要审稿风险**：

- 被视为修 bug 或工程细节。对策是给出一般原则、自动构建、跨查询类别验证；只有 chair 和 table 两类会显得单薄，可以在离线受控视点中加 sofa、bed 两类查询。
- 只有两个查询类别。
- 真目标接受率的提升，能否转化成闭环成功率，还受接近点和 Spin 足迹问题限制（G3.8 局限）。
- WordNet 层级与视觉易混并不一致。例如 `stool` 与 chair 是否同级，需要事先定好口径。

### C2 保形 / Neyman–Pearson 校准的提交门控【备选】

**方法**：

1. 把多数帧规则改写成统计量 s = 6 帧 margin 的第 4 大值，ACCEPT 当且仅当 s ≥ θ。
2. 在校准负样本（经截图核实的易混物和非目标）上，取 θ̂ = 第 ⌈(n+1)(1−α)⌉ 小的 s。在可交换性下，单次验证的错接受概率 ≤ α，这是类条件 split conformal / NP 型保证，见 Angelopoulos & Bates 的教程（[arXiv 2107.07511](https://arxiv.org/abs/2107.07511)）。
3. 按距离分层（<3 m、≥3 m）做 Mondrian 校准，得到分层保证。
4. 回合级错发布要求跨多次验证都成立，可以用并界（每回合验证次数 K 的上界 × α），或用 Learn-then-Test（[arXiv 2110.01052](https://arxiv.org/abs/2110.01052)）同时选 (θ, k-of-6) 并控制风险。

**先前工作【核】**：

| 工作 | 内容 | 与本项目的关系 |
|---|---|---|
| KnowNo（Ren 等，CoRL 2023 Oral，[arXiv 2307.01928](https://arxiv.org/abs/2307.01928)，[项目页](https://robot-help.github.io)） | 用保形预测校准 LLM 规划器，以获得任务完成率保证，并决定何时求助 | 机器人保形的代表作，作用对象是 LLM 选项集 |
| Explore until Confident（Ren 等，RSS 2024，[arXiv 2403.15941](https://arxiv.org/abs/2403.15941)，[代码 Stanford-ILIAD/explore-eqa](https://github.com/Stanford-ILIAD/explore-eqa)，入口 `run_vlm_exp.py`） | 用保形校准 VLM 的问答置信，**决定何时停止探索** | 与"何时提交"在结构上最像；任务是 EQA，不是 ObjectNav 的目标确认 |
| CPNav（Chen 等，arXiv 2611.10366，2026-11） | 用保形校准 VLM 的**动作分数**（基于 oracle 轨迹），按 Beta 分位数修正 α，给出"oracle 一致轨迹被保留"的概率保证；目标检测由另一个 VLM 完成 | 已经是 ObjectNav 中的保形工作，但**校准的不是目标确认/提交门控**（HTML 全文的方法目录核实到 III-E 一节） |
| CovNav（Wu 等，arXiv 2610.27677） | 用保形决定小 LLM 何时切换到慢思考 | 校准的是推理调度，不是检测 |
| Andéol 等（[arXiv 2304.06052](https://arxiv.org/abs/2304.06052)） | 保形预测和保形风险控制用于目标检测（铁路信号） | 检测保形的先例 |
| Conformal Risk Control（Angelopoulos 等，[arXiv 2208.02814](https://arxiv.org/abs/2208.02814)，[代码 aangelopoulos/conformal-risk](https://github.com/aangelopoulos/conformal-risk)，`core/get_lhat.py`，README 称仅 5 行） | 控制任意单调损失的期望 | 可以把"错发布"作为单调损失直接套用 |
| Fisch 等（ICML 2022，[PMLR v162](https://proceedings.mlr.press/v162/fisch22a/fisch22a.pdf)） | 限制假阳性数量的保形预测集 | 只核实到检索摘要 |
| Munim 等（[arXiv 2611.20715](https://arxiv.org/abs/2611.20715)） | 词表变化后，保形风险控制的保证会失效：ADE20K 在 α=10% 下，从 150 个名字扩到 845 个时风险达到 15.4% | **直接相关的警告**：YOLO-World 的 T-CSPLayer 用 max-sigmoid 把所有词的文本嵌入注入图像特征（[arXiv 2401.17270](https://arxiv.org/abs/2401.17270) 式 2，HTML 全文核实），分数依赖词表，所以**换词表（C3）后必须重新校准**。C1 只改分组、不改词表，分数不变 |
| Soon & Hsieh（ICPR-W 2026，[arXiv 2607.10993](https://arxiv.org/abs/2607.10993)） | OVD 置信是尺度与语义的有偏混合，YOLO-World 也受影响；按尺度设阈值几乎无效 | 支持"按距离或框尺寸分层校准"的动机，也提示单纯分层可能不够 |

**差异是否真实**：【推】在 ObjectNav 或四足导航中，"对提交/验证门控做有限样本错接受率保证"的工作，本次检索没有找到。最近的 CPNav 和 CovNav 校准的都是动作或推理调度。所以差异真实，但"把 split conformal 套到一个阈值上"在方法上很薄，审稿人会问保证在什么分布上成立。

**可行性（关键障碍）**：

- 统计本身离线可算。
- 但**开发集只有 1 个易混实例**。按实例聚类后有效样本太小，≥3 m 的分层阈值在留出集上已经被证伪（第 2.2 节第 6 条）。
- "其他"组的标签有噪声，必须先清洗。

**最小实验**：

1. 新建 2–3 个校准布局，与 v4–v6 互斥，放入 6–10 个不同的易混家具。
2. 用 G3.4 B 的受控视点流程，从发现位姿与 1–6 m 环带采集视点，用独立相机，不跑闭环，按 G3.4 B 的经验约需 1–2 天。
3. 先截图核实负样本标签，再在校准布局上定 θ̂(α, 距离层)。
4. 在第三次留出上，报告错接受率与 α 的经验对照（风险–覆盖曲线），以及闭环错发布率。

**贡献句**：

> "A distribution-free calibrated commit gate whose per-verification false-accept rate is bounded by α under layout exchangeability; the hand-tuned θ=−0.10 corresponds to α≈0.1 on development confusers."

**审稿风险**：

- 可交换性只在"同一场景的布局变体"之间勉强成立，跨场景没有保证。
- 回合级保证需要并界，会偏松。
- 样本量小，α 只能取 0.1 左右：n<19 时 α=0.05 不可达。

### C3 自适应/场景相关的对比词表

- **先前工作【核】**：
  - ApexNav、AECNav 用 LLM 生成易混词（见旧调研）。
  - NegLabel（Jiang 等，ICLR 2024 Spotlight，[arXiv 2403.20078](https://arxiv.org/abs/2403.20078)，[代码 tmlr-group/NegLabel](https://github.com/tmlr-group/NegLabel)）从大语料挖掘负标签做 OOD 检测，但挖的是**远离** ID 的负标签。本问题需要的是**近邻**易混物，方向相反【推，依据摘要与 README，挖掘细节未读全文】。
- **可行性**：RGB 全部保留，可以用 `yolov8l-worldv2.pt` 离线重跑。验证帧约 514×6 ≈ 3,100 帧，再加 G3.4 B 的 2,910 帧。按 G1 每帧约 14 ms 估算，推理只需几分钟，主要工作量在搭脚本。分数依赖词表（T-CSPLayer），所以每种词表都要重跑，并且要重新校准（见 C2 的警告）。
- **评估**：与 ApexNav/AECNav 的差别只剩"词的来源"。C1 的数据已经显示，主要问题不在"缺易混词"，而在"多了下位词"：负样本被拒时的主竞争词 `buffet, counter, sideboard` 已经在词表里。【推】作为 C1 的扩展消融即可，不单列为贡献。

### C4 序贯 / 贝叶斯证据累积（种子 a）——不成立

- 逐帧 SPRT 要求帧间（条件）独立。实测组内相关约 0.95，6 帧跨 0.67 s，是近乎重复的图像（第 2.2 节第 1 条）。在这种情况下，SPRT 的 Wald 误差界没有意义；早停最多省下不到 1 s，而 static 每回合的验证耗时中位数约 13 s，主要花在转身和等待上。
- 改成跨视点或跨时间累积，就变成 AECNav（cluster 级 log-odds）和 SG-Nav（累加到 S_thres、N_max 次放弃）的方案，差异消失。
- 【推】可以在论文中写一句诚实的分析："the 6 frames are near-duplicates (ICC≈0.95); majority voting acts as a debouncer around θ rather than as independent evidence"。这也解释了为什么多数帧规则只把易混家具从 1 降到 0（G3.5 C）。

### C5 低视角可靠性模型 + 机会式验证（种子 d）——收益难以证明

- **数据事实【核】**：易混家具的误接受只出现在 <3 m（第 2.2 节第 2 条）；G2h 中各高度的接受率都随距离上升（决策记录 G2f/G2h 结论）；G3.4 B 中，>6 m 的真目标 static 接受 40/46。
- 因此，可靠性模型给出的决策几乎就是"<3 m 不验证，退后或等路过"。现在的主线"不为验证而靠近"已经覆盖了大部分收益。剩下的增量只在"发现距离 <3 m 时推迟"这种情况，而在 G3.4 B 中，真目标在 <2.5 m 处发现的只有 15/88。
- **先前工作**：
  - RefBeliefNav 在 [0.5, 3] m 内选主动视点（旧调研【核】）。
  - He（IEEE MSN 2026，[arXiv 2607.13361](https://arxiv.org/abs/2607.13361)）发现检测置信反映的是"类别存在"而不是可见性，在遮挡下会触发到同类干扰物上【核：摘要】，可以作为"需要几何可靠性信号"的动机。
- **可行性**：可以离线拟合模型（G2h 的 `visibility.csv` 加 G3.4 B 的 `viewpoints.csv` 截断列），但"推迟"策略的价值必须靠闭环证明，而 Spin 足迹问题会持续污染闭环（G3.8 结论）。【推】风险高，不推荐作主创新。距离分层的部分已经并入 C2。

### C6 历史帧回溯验证（种子 e，多视角一致性）

- **思路**：实例图保存观测 ID 和相机位姿；选中候选后，对过去看到它的若干个**视角确实不同**的关键帧懒惰地跑 V2，用跨视角证据判定，不停车也不转身。这样可以回避 C4 中的"同质帧"问题，也回避 Spin 足迹的失败。
- **先前工作【核】**：
  - DRIVE-Nav（[arXiv 2603.28691](https://arxiv.org/abs/2603.28691)）保存代表视图并做跨帧验证。
  - ZONDA 有观测缓冲和多尺度视图交给 VLM（旧调研）。
  - AECNav 有时间累积。
- **可行性**：**离线不可行**。`frames.jsonl` 中没有逐帧位姿，也没有 rosbag，无法把历史帧关联到实例。需要先改记录，让 instance_map 写出观测→实例的关联和相机位姿，再跑闭环（至少开发加留出约 72 回合以上）。
- 【推】技术上有吸引力（能直接减少 `spin_aborted`、`no_viewpoint` 这类非感知失败），但离 2027-01 只剩约 10 周，同时要新增记录、闭环和写作，风险高。可以写进 future work。

---

## 4. 排序与推荐

| 排名 | 候选 | 方法新颖度【推】 | 离线可验证性 | 时间风险 | 结论 |
|---|---|---|---|---|---|
| 1 | **C1 层级一致的划分** | 中低（原则新，实现简单） | 高（精确重放） | 低 | **首选** |
| 2 | **C2 保形校准门控** | 中（ObjectNav 提交门控上未见先例） | 中（缺易混校准样本） | 中 | **备选**，可以与 C1 叠加 |
| 3 | C6 历史帧回溯验证 | 中 | 无 | 高 | 后续工作 |
| 4 | C3 自适应词表 | 低 | 中（需重跑） | 中 | 作为 C1 的消融 |
| 5 | C5 机会式验证 | 中低 | 低 | 高 | 不推荐；距离分层并入 C2 |
| 6 | C4 逐帧序贯检验 | 低 | 高（但结论为负） | — | 不成立，只写一句分析 |

**推荐组合**：C1 + C2 写成一个方法节："taxonomy-consistent, calibrated commit verification"。

- C1 解决接受真目标这一侧的瓶颈。G2e 以来，这一侧一直不达标；TriHelper 的作者也承认，屏蔽假目标会让真目标来不及找到。
- C2 给拒绝易混物这一侧一个可以陈述的错接受率保证，并把事后选定的 θ=−0.10 改写成 α≈0.1 的校准结果，正面回应"规则是看过数据后定的"这一透明度问题。

两者都插在现有"原地验证"的同一位置，不改探索、接近和 Nav2，不受 Spin 足迹问题影响。

**最小实验清单**（按顺序）：

1. **冻结 C1 规则（不看任何留出数据）**：装好 NLTK WordNet，写一个自动划分脚本，对 155 词逐词输出 P/C/B 并人工审阅，审阅时只看词表不看数据，然后写进预注册。工作量约 0.5 天。
2. **校准布局 c1–c3**：沿用 G3.5 流程，放入 6–10 个新的易混家具，与 v4–v6 及留出 3 互斥。用 G3.4 B 方式做受控视点采集，用 G3.2 的截图法核实标签。约 1–2 天。
3. **离线**：在开发集和校准布局上定 θ̂(α=0.1，按 <3 m 和 ≥3 m 分层)。报告 P0/P1、固定 θ/保形 θ 的 2×2 消融。约 0.5 天。
4. **第三次留出闭环**：v4–v6 新种子（例如 67/77/87），static-P0 与 static-C1+C2 配对，共 72 回合；如果时间允许，再加 none 36 回合，与留出 3 配对。约 10–15 小时。
5. 写作时，把 G3.6 和 G3.8 的主结果保持原样，C1+C2 作为在第三次留出上检验的"方法增强"。

**对截止日期的风险**：步骤 1–3 可以在 12 月第一周前完成，步骤 4 约需 2 天机时（含基础设施重跑余量），与"12 月中旬起写作"的计划兼容。最大的风险是 Spin 足迹问题继续压低闭环成功率，导致 C1 带来的真目标接受提升无法转化为成功率。所以主指标应当是视点级的接受率与错接受率，加上闭环错发布率；成功率只要求"不低于"即可。

## 5. 局限与未核实项

- **泄漏**：本文已经在 G3.6 和 G3.8 的留出集上看过 P1、P2 和保形草算的结果。这些数字只能作为可行性证据，不能写成新方法的检验结果。
- **WordNet 关系没有核实**：本机没有 nltk，WordNet 网页版无法访问。`armchair`、`swivel chair`、`coffee table`、`pool table` 属于下位词是常识判断；`counter`、`countertop`、`stool`、`sideboard` 在 WordNet 中的位置【未核实】。P1 是本文为了估算量级而手工给出的划分，**不是**拟冻结的规则。
- 真值分组按"最近同类真值 ≤1.5 m"判定，"其他"组含明显噪声（第 2.2 节第 5 条）；易混家具组只覆盖 table 查询对 cabinet 的情形。
- 72 个 `frame_verdict` 视点没能匹配到 `verify.jsonl`，原因未查。
- 文献方面：CHiLS、SHiNe、KnowNo、Explore-until-Confident、CRC、LTT、Andéol、NegLabel、YOLO-World、CPNav、CovNav、Munim、Soon & Hsieh、He、DRIVE-Nav、AECNav 都核实了 arXiv 摘要页；CPNav 和 YOLO-World 另外检索了 HTML 全文的相关段落。Lee 等 HCC 与 Fisch 等只看到检索摘要。RTNav 是否处理下位词【未核实】。SPRT 原文（Wald 1945）没有在线核对。GitHub 网页访问超时，代码仓库只读了 README（explore-eqa、conformal-risk、ltt、NegLabel），没有读源码；SHiNe 的 README 没能取到；KnowNo 的代码路径【未核实】。
- 本文没有运行任何检测器或仿真；所有数字都来自已有 CSV/JSONL 的重新统计。

## 参考文献

1. Novack et al., CHiLS: Zero-Shot Image Classification with Hierarchical Label Sets, ICML 2023. https://arxiv.org/abs/2302.02551
2. Liu et al., SHiNe: Semantic Hierarchy Nexus for Open-vocabulary Object Detection, CVPR 2024. https://arxiv.org/abs/2405.10053
3. Lee et al., Exploring Hierarchical Consistency and Unbiased Objectness for OVD, CVPR 2026 Findings. https://arxiv.org/abs/2604.23344
4. Jiang et al., NegLabel, ICLR 2024. https://arxiv.org/abs/2403.20078 ；https://github.com/tmlr-group/NegLabel
5. Ren et al., Robots That Ask For Help (KnowNo), CoRL 2023. https://arxiv.org/abs/2307.01928 ；https://robot-help.github.io
6. Ren et al., Explore until Confident, RSS 2024. https://arxiv.org/abs/2403.15941 ；https://github.com/Stanford-ILIAD/explore-eqa
7. Angelopoulos & Bates, A Gentle Introduction to Conformal Prediction. https://arxiv.org/abs/2107.07511
8. Angelopoulos et al., Learn then Test. https://arxiv.org/abs/2110.01052 ；https://github.com/aangelopoulos/ltt
9. Angelopoulos et al., Conformal Risk Control. https://arxiv.org/abs/2208.02814 ；https://github.com/aangelopoulos/conformal-risk
10. Andéol et al., Confident Object Detection via Conformal Prediction and Conformal Risk Control. https://arxiv.org/abs/2304.06052
11. Fisch et al., Conformal Prediction Sets with Limited False Positives, ICML 2022. https://proceedings.mlr.press/v162/fisch22a/fisch22a.pdf
12. Chen et al., CPNav, arXiv 2026. https://arxiv.org/abs/2611.10366
13. Wu et al., CovNav, arXiv 2026. https://arxiv.org/abs/2610.27677
14. Munim et al., Calibrate Once, Grow the Vocabulary, arXiv 2026. https://arxiv.org/abs/2611.20715
15. Cheng et al., YOLO-World, CVPR 2024. https://arxiv.org/abs/2401.17270
16. Soon & Hsieh, Confidence Scores in Open-Vocabulary Detection Are a Biased Mixture of Scale and Semantics, ICPR-W 2026. https://arxiv.org/abs/2607.10993
17. He, Detector Confidence Signals Presence Rather Than Occlusion in Cluttered Manipulation, IEEE MSN 2026. https://arxiv.org/abs/2607.13361
18. Gao et al., DRIVE-Nav, arXiv 2026. https://arxiv.org/abs/2603.28691
19. Liu et al., AECNav, arXiv 2026. https://arxiv.org/abs/2608.10817
20. ADE20K SceneParsing `objectInfo150.csv`. https://raw.githubusercontent.com/CSAILVision/sceneparsing/master/objectInfo150.csv
21. 本项目：[决策记录](DOG_MAIN_INNOVATION_DECISION_20261113.md)；[先前调研](DOG_INNOVATION_SUFFICIENCY_RESEARCH_20261113.md)；`semantic_mapping/runtime/ovn/verification.py`、`detector.py`、`task_manager.py`（`majority_verdict` L53–57）；批次 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/` 下的 G2h、G3.4 B、G3.6、G3.8。
