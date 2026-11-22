# "发布前验证"主创新的新颖性、必要性与复用调研（2026-11-13）

日期：2026-11-13，Asia/Taipei。本文是文献调研和代码核对，没有运行仿真、推理或实验，也没有改动代码。仓库 `semantic_mapping` 当前在分支 `g1-ovn`，HEAD 为 `23a7c38b40f052ed33f4dcb0c591d294d3baac39`，工作树有既有未提交修改。OVN 代码（`semantic_mapping/runtime/ovn/`、`launch/ovn_sim.launch.py`）**尚未纳入 Git 跟踪**，下文行号指当前工作树中的文件。

标记约定：**【核】**表示已对照一手来源（论文 PDF 原文、官方代码或本仓库文件/批次记录）核实；**【推】**表示本文的推断或建议。论文方法均从 arXiv 全文 PDF 检索相关章节阅读，不只看摘要；代码方面只读了 VLFM 官方仓库的两份文件，SG-Nav、UniGoal、ApexNav 等的代码未读。

## 摘要

1. **新颖性（问题 1）**：在"发布/停止前再核验候选，不通过就排除并继续探索"这个层面上，本方案**不新**。【核】SG-Nav（NeurIPS 2024）的 re-perception、UniGoal（CVPR 2025）的 goal verification + blacklist、CogNav（ICCV 2025）的 Candidate Verification、TriHelper 的 VLM 复核、RTNav（2026）的"3 m 内复核 + 三次拒绝后拉黑"都已发表或公开。"目标类与干扰类得分差"的核心思路也已出现：ApexNav（RA-L 2025）用 LLM 生成的易混类别检测并做标签融合；AECNav（arXiv 2026-08）在 Unitree Go2 上用"goal 分数 − confuser 分数 ≥ δ"做对数几率证据。本方案剩下的可区分之处比较窄：检测阶段用小词表、只在验证这一步才启用大的通用词表（ADE20K-150）；验证视点放在中距离而不是近处；不依赖 LLM/VLM；LiDAR 实例图 + Nav2 四足系统。【推】仅凭它投 RA-L 很难；投 IROS 属于边缘，必须配上跨场景、同管线复现的强对照和低视角机理分析；与系统和评测贡献合在一起投中科院 Q2/Q3 期刊，机会相对更大。
2. **必要性（问题 2）**：【核】已发表的失败分解里，"误检/错认目标"普遍是主因之一。BeliefMapNav 的 HM3D 失败中 FP 占 44.3%；ApexNav 在三个数据集上 FP 都超过全部回合的 11%；OneMap 关掉共识过滤后 FP 从 19.5% 升到 26.6%；OpenFMNav 中错认目标占全部回合 15.2%（约为失败的 34%）。Gervet 等的仿真基准中，分割错误占全部回合 10.1%、占失败（18.6%）的过半，但口径同时包含漏检。本项目 G1【核】：OVN-B、OVN-F 各 12 回合，7 次失败中各有 5 次是错发布。【推】错发布确实是本系统的首要失败，因此机制是必要的；但在开发场景里它主要能降低错发布率，不一定能提高成功率，因为真 CoffeeTable 几乎检测不到。
3. **在线还是离线（问题 3）**：【核】当前 OVN 管线是**边探索边在线建实例图**。检测节点以 5 Hz 定时处理最新的 RGB–LiDAR 配对，实例图节点逐条消息增量更新；任务管理器在环视/探索中每秒检查一次是否出现可发布实例，出现就抢占当前探索动作并发布接近点。不存在"先建图、再导航"的分离阶段。不过一旦进入 APPROACH 状态，就不再重新评估语义。
4. **旧工作复用（问题 4）**：【核】`STATIC_CONFIRMATION.md` 本身就是"发布前有界复查"，与新方案同属一类，而且它的开发实测结论是 NO_GO：0 次正确复查通过，`always` 还把墙面误目标"确认"了。【推】论文应把它写成作者自己的前序负结果和消融臂，用它说明"同一模型、同一类别空间原地复看，修正不了一致性语义偏差"，由此引出"更换假设空间（干扰类词表）+ 更换视点"。GA-BSVM 降为系统组件或可选的异模型第二意见。公平对比协议、预注册、v5 接触审计、独立 GT 验收和阶段失败分解可以直接作为评测方法学。FAST-LIO、投影、Nav2、Goal Bridge 和批次执行器作为系统基础复用。

---

## 1. 新颖性与充分性

### 1.1 逐篇机制对照

下表只列与"发布前抑制误检"直接相关的机制。"与本方案差异"一栏的写法：先引用原文事实，再写本文判断。本方案（下称 **VbC**）的定义为：选中候选后，走到距离约 2.5–4 m 的验证视点，用 V0 检测词表加 ADE20K-150 干扰类重新检测，按"目标类得分 − 最佳干扰类得分"的 margin 决定接受或拒绝；拒绝的实例进黑名单，然后继续探索。

| 工作（出处） | 误检/验证机制【核，含原文位置】 | 与 VbC 的差异 |
|---|---|---|
| **VLFM**（Yokoyama 等，ICRA 2024） | 论文：COCO 类用 YOLOv7，其他类用 Grounding-DINO，再用 MobileSAM 取轮廓；检测到目标后直接接近，进入成功半径就 STOP（§III-C）。论文没有误检失败的分解。代码：COCO 阈值 0.8、非 COCO 0.4（`base_objectnav_policy.py` L58–59、L232–233）；可选用 BLIP-2 VQA 逐框回答"Is this a …?"，默认关闭（L56、L323–337）；`ObjectPointCloudMap.update_explored` 会把"远处或贴图像边缘"的检测在该区域进入视野半程后删除，注释称其为"suppresses ephemeral false positives"的启发式（`object_point_cloud_map.py` L102–132）；距相机不到 1 m 的检测不入图（L66–69）。 | 只有逐帧阈值和远距离启发式，近距离的稳定误检会被直接提交。VLFM 没有专门的验证动作，也没有干扰类。它是最常见的基线骨架，可以作为"无验证"对照。 |
| **CoW**（Gadre 等，CVPR 2023） | 定位器输出阈值化（"Post-processing"，§3）；失败分为探索失败、定位器从未触发、规划失败（Fig. 6），**没有单列 FP**；附录明确说定位器需要权衡阈值的精度与召回。 | 没有验证机制，只能作背景。 |
| **ESC**（Zhou 等，ICML 2023） | 用 GLIP 检测；Table 4 的 detection error 包括"看见没检出"和"未出现却以为检测到"两种。 | 没有验证机制；它的失败统计见第 2 节。 |
| **L3MVN**（Yu 等，IROS 2023） | 在闭集检测器上微调，用 LLM 选前沿；全文没有核验步骤。 | 无。 |
| **VoroNav**（Wu 等，ICML 2024） | Voronoi 图加 LLM；附录 B.2 有失败分解，没有验证机制。 | 无，仅提供失败数据。 |
| **OpenFMNav**（Kuang 等，NAACL 2024 Findings） | DiscoverVLM 生成开放类别，构建 VSSM；Fig. 3 的失败分类里，Detection 指"把错误物体认成目标"。没有显式复核。 | 无，仅提供失败数据。 |
| **InstructNav**（Long 等，CoRL 2024） | DCoN 与多源价值图；全文没有针对目标误检的复核。 | 无。 |
| **GAMap**（Yuan 等，NeurIPS 2024） | 几何部件与可供性多尺度引导探索；没有找到误检复核。 | 无。 |
| **SG-Nav**（Yin 等，NeurIPS 2024）§3.3 | **Graph-based re-perception**：检测到目标后接近它、"observe it from multiple perspectives"，每次观测得分 S_k = C_k·Σ_j P_j^sub/D_j（检测置信度乘以场景图上下文的 LLM 似然，式 3）。累加到 S_thres=0.8 判为成功；在 N_max=10 次内达不到就放弃该物体，继续探索（式 4，§4.1）。消融：去掉 RP 后 SR 下降 3.6/4.3/5.4（MP3D/HM3D/RoboTHOR），SPL 只增加约 1（Table 2）。Fig. 10 仍有一例"shelf 误认作 cabinet"没被拦住。 | 与 VbC 同属"接近→多次观测→放弃→再探索"。差异在于：SG-Nav 的证据是"检测置信度 × 上下文先验"，假设空间没有变化，也不规定视点；VbC 改变的是分类假设空间（加入干扰类），并选择距离。审稿人很可能拿 SG-Nav 当直接先例。 |
| **UniGoal**（Yin 等，CVPR 2025）§3.3–3.4 | 阶段 3 中，接近已匹配的物体 o 时，用 LLM/VLM 修正局部场景图，置信 C_t = N_t + M_t + S_t − λD_t（式 8），t 步内超过 C_thr 才验证通过，否则"o will be excluded"。**Blacklist**：阶段 3 验证失败时，把匹配对移入黑名单，不再参与匹配；若之后修正了图，再移出（§3.4）。消融（HM3D IIN）：去掉 goal verification 后 SR/SPL 从 60.2/23.7 降到 58.2/22.4，去掉 blacklist 后为 50.6/17.3（Table 2–3）。 | "验证失败→拉黑→继续"这个结构已经被 UniGoal 明确提出并做了消融，**VbC 的黑名单不能算贡献**。两者的区别在于验证信号：UniGoal 用图结构一致性，VbC 用干扰类 margin。 |
| **CogNav**（Liu、Xu，ICCV 2025） | 用 LLM 决定认知状态；"Candidate Verification: Navigate to additional landmarks to verify the potential target object"，验证后可以退回 Broad Search。消融：去掉 CV 后 SR −3.7，SPL +7.8（§4.4、Table 3）。 | 同属"走到别处再看"。验证视点由 LLM 选地标；VbC 用几何距离规则选视点，不用 LLM。 |
| **TriHelper**（Zhang 等，IROS 2024）§III-B-3 | **Detection Helper**：对已识别目标调用 Qwen-VL 做二分类复核，提示词为"judge whether T_i exists in this picture"。Table II：基线的检测失败占回合 16.95%，加上该 helper 后为 13.90%；作者也承认屏蔽假目标有时会让真目标来不及找到。 | 逐帧 VLM 复核，没有新视点，也不做干扰类对比。VbC 的优势在算力和可复现性；劣势是在开放语义上的判别力可能不如 VLM（【推】需要实验对照）。 |
| **OneMap**（Busch 等，ICRA 2025）§III-D | **Consensus filtering**：只有在检测器触发、且地图中对应区域的相似度排在前 5% 时才算检测到。Table II：FP 率从 26.6% 降到 19.5%，SR 从 48.2 升到 55.8。实机为 Spot + D455 + Livox Mid-360 + FAST-LIO2 + YOLO-World。 | 用地图特征和检测器做异源一致性，没有专门的验证动作。**传感/检测栈与本项目几乎相同**，是很合适的同类基线，也是一个"四足 + YOLO-World + FAST-LIO"已被做过的证据。 |
| **ApexNav**（Zhang 等，RA-L 2025）§IV-C | **Target-centric semantic fusion**：LLM 生成"easily misclassified as the target"的相似物体列表，一起送入检测器；每个点云簇按标签融合置信和体积（式 2）；在视野内却未检出时，用 c=0 下调置信；取 c·n 最大的标签为最佳匹配，等于目标且超过自适应阈值 c_th 才导航，低于阈值的作为"suspected"留到前沿耗尽时再处理。消融（HM3Dv2）：完整方法 SR 76.2；去掉相似物体、去掉融合、改用最大置信融合后，SR 介于 55.0 到 75.0（Table IV，由 PDF 文本解析，列对应关系请对照原表）。 | 这是"目标 vs 易混类"的直接先例：易混类全程开启，靠时间融合，没有专门的验证视点。本项目 G2a 已测到全程开大词表会损失召回（见 1.3），所以"只在验证时开"是能区分的工程设计，但概念上很接近。 |
| **BeliefMapNav**（Zhou 等，NeurIPS 2025）§3 | 检测器检出后由 GPT-4o 复核"verify detected objects; if confirmed …"再定位。附录 A.7：即便如此，HM3D 失败中检测 FP 仍占 44.30%。 | 单帧 VLM 复核；它的失败数据说明单帧复核远不够。 |
| **GOAT**（Chang 等，2023） | 实例记忆匹配时只和同类实例比较，匹配准确率提高 23%，"preventing false positives from getting matched"。 | 面向图像/实例目标，属于背景。 |
| **IEVE**（Lei 等，CVPR 2024，实例图像目标导航） | 摘要：在 exploration / verification / exploitation 之间切换，思路是"getting closer to confirm"。正文未读。 | 核心思路是"靠近确认"；VbC 的 G2e 数据反而显示靠近后接受率下降（见 1.3），可以作为反例讨论。 |
| **RTNav**（Lee 等，arXiv 2608.26496，2026-08） | OWLv2 检测时把目标别名与**固定 399 类室内/LVIS 词表**一起作为提示词；实例要在三个不同视点（位移 ≥0.1 m 或偏航约 3°）被观测才确认；Qwen3.5-9B 的 yes/no 验证要求 p_yes>0.90；连续三次 p_yes≤0.50 就**拉黑**；检测距离超过 3 m 或被图像边缘截断时，先接近，在 3 m 内再次验证，失败就放弃（附录 c）。 | 与 VbC 的要素重合度最高：大词表、接近复核、拉黑、继续探索。差异是 RTNav 全程开着大词表，并把 VLM 作为最终裁决；VbC 只在验证时开大词表、不用 VLM，且验证距离偏向中距离而非"≤3 m 越近越好"。 |
| **AECNav**（Liu 等，arXiv 2608.10817，2026-08，letter） | LLM 为每个目标生成至多 3 个 confuser，与目标一起提示 SAM3；当 s_g ≥ s_conf+δ 时加正证据，s_conf ≥ s_g+δ 时加负证据，两者之间不更新（式 6）；视野内未检出时扣证据（式 7）；信念在时间窗内持续超过 τ_stop 且距离足够近才停止；证据不足时做主动取证式探索。消融：confuser 项 +1.8 SR，miss 项 +1.3 SR。**实机在 Unitree Go2 + D455 上 38/40 成功**，图 4 展示"confuser evidence rejects two sofas while searching for a chair"。 | **最危险的先例**：用目标与干扰类 margin 判真伪，平台也是 Go2。差异是 AECNav 只有约 3 个 LLM 生成的 confuser，全程开启，证据随时间累积；VbC 用 150 类通用词表、只在验证时开启、需要专门的验证视点、不依赖 LLM。审稿人很可能认为 VbC 是它的弱化或变体。 |
| **ZONDA**（Liang 等，arXiv 2607.21025，2026-07）§III-C | 为每个目标实例保存观测缓冲，按 Q = S_raw·f_area·f_edge 打分；到达候选后取近、远多尺度视图交给 VLM 交叉判断。去掉后 HM3D SR 从 66.5 降到 41.5。 | 也是"多视角验证"，用 VLM。 |
| **RefBeliefNav**（Huang 等，arXiv 2610.15375，2026-10）§3.4.2 | 证据不足时，在 [d_min, d_max]=[0.5, 3.0] m、视场与射线可见性约束下选主动观测视点，再决定是否提交；实机在 **Unitree Go2** 上。 | "提交前主动选视点"在四足上也已出现。 |
| 其他 2026 预印本 | Fast–Slow ReAct（2608.09816）：逐检测 VLM 验证门，拦下 16.7% 的候选；SR-Nav（2603.18443）：空间关系一致性纠正 FP；SER-Nav（2606.10348）："reliability-aware commitment gate"；NavProbe（2609.27526）：用检索到的证据推翻已接受的检测并重开搜索。 | 都说明 2026 年"提交前验证"已是拥挤方向。 |
| PInVerify（Jiang，CVPR 2026 FMEA Workshop） | 离线主动实例验证基准，六扇区视点，含不可达和陷阱视点；作者报告三种 NBV 策略都没有带来可靠提升。 | 说明"选视点做验证"本身值得研究，但收益并不显然。 |

### 1.2 本方案剩余的可辩护差异

【推】按与文献的距离从近到远排列：

1. **黑名单、拒绝后再探索、接近复核**：UniGoal、SG-Nav、RTNav 都已有。**不能作为贡献**，只能写成系统行为。
2. **目标类 vs 干扰类 margin**：ApexNav 的标签融合、AECNav 的 δ-margin 都已有。只有在"干扰类集合的来源与使用时机"上有差异，可写成**设计选择**，但需要实验证明它优于 LLM-confuser 全程开启。
3. **检测与验证解耦词表**：检测用小词表保证召回，只在验证步启用大的通用词表保证精度。G2a 给出了直接的数据动机：全程使用 V2 时，chair 召回从 74.24% 降到 54.29%，table 从 50.70% 降到 40.85%，table 误检从 47 次降到 0（【核】G2a 表）。RTNav 全程用 399 类，没有报告召回代价；本文没有找到别人对这种"按需扩表"的召回—精度权衡做过量化。**这是目前最干净的可区分点**，但单独作为算法仍然很薄。
4. **验证距离反直觉**：G2e 中，d4.0 的接受率最高，近距离反而更低（【核】G2e 距离分层）。IEVE"getting closer to confirm"、RTNav"在 3 m 内复核"、RefBeliefNav 的 d_max=3 m 都隐含"近一些更好"。如果这一现象能在多场景和低相机高度下复现，并给出几何解释，就会成为**四足低视角特有的发现**。不过目前样本很少（table d≤2.5 m 去重后只有 3+9 个），且来自单一场景。
5. **无 LLM/VLM、低算力**：G1 检测约 14 ms/帧（【核】G1 表 3）。这是部署优势，但 IROS/RA-L 审稿人一般不认为它本身构成新颖性。

### 1.3 坦率评估

- 【推】**单独作为主创新：不足以支撑 RA-L，IROS 也偏弱。** 理由如下：概念层面已有 SG-Nav、UniGoal、CogNav；"干扰类 margin"已有 ApexNav、AECNav；"四足 Go2 + 主动视点 + 验证"已有 AECNav、RefBeliefNav；本项目的证据目前只来自单场景（Small House）、两个查询类别、每臂 12 回合的开发集。如果审稿人知道 AECNav，最可能的意见是"incremental over ApexNav/AECNav"。
- 【推】**与系统和评测打包后：投 IROS 有机会，但需要补齐以下几点。** (a) 至少 3 个未参与开发的场景，按预注册冻结参数一次性跑完；(b) 在同一管线里复现竞争机制作为对照，包括 G1 无验证、SG-Nav 式置信累加、ApexNav/AECNav 式 LLM-confuser 全程开启、RTNav 式大词表全程开启、VLM yes/no 复核、原地复看（静态确认）；(c) 同时报告错发布率（WPR）与成功率（SR），并给出风险–覆盖曲线；(d) 有机理性的分析，例如低视角下的距离与可见性。中科院 Q2/Q3 期刊对"系统 + 严格评测 + 一个验证模块"的接受门槛一般低于 RA-L，相对现实。
- 【推】**能显著加强的方向**（按性价比排序）：
  1. **把"低视角"做成核心论点。** Go2 相机安装在 `base_link` 上方 0.14 m 处（【核】`go2_description/xacro/robot.xacro` L183–187）。机身参考高度 0.225 m（【核】G1 冻结参数），所以光心离地约 0.36 m（【推】未计入俯仰）。Habitat HM3D ObjectNav 的相机高度为 0.88 m（【核】habitat-lab `objectnav_hm3d.yaml`）。VLN-PE（ICCV 2025）发现，相机约 0.5 m 的四足在 VLN 上"nearly fail completely"（【核】§5）；但本文没有找到在 ObjectNav 上系统测量"相机高度 × 距离 → 误检/混淆"的工作。Gazebo 可以在同一场景扫描相机高度（例如 0.36 m 与 0.88 m），测出错发布率随高度、距离的变化，再用"低于台面看不到台面"的几何关系解释为什么中距离优于近距离。这样，"验证视点规划"就有了四足特有的依据，而不只是经验阈值。
  2. **把验证视点从固定距离改为可见性驱动**：在 2.5–4 m 环带上，按候选 AABB 的可见比例、离图像边缘的距离和遮挡射线打分，与 RefBeliefNav 式 [0.5, 3] m 的主动观测做对照。
  3. **姿态作为验证动作**：Go2 能站高或俯仰（已有 `LITE3_CAMERA_VIEW_AND_POSTURE_20261011.md` 的接口调研），这是轮式和 Habitat 智能体没有的动作。但要注意 Lite3 实机运动受 `MOTION_READY=NO` 门禁约束，只能先在 Gazebo 的 Go2 上做。
  4. **决策层改为代价敏感的拒识**：报告 WPR–SR 权衡，把"错发布比不发布更糟"写成显式代价，与公平协议中的 WPR 定义衔接。
  5. **异模型第二意见**：同一启动里已经在运行 SegFormer-B0（ADE20K）+ GA-BSVM（【核】`config/semantic_mapping_sim_indoor.yaml` L7、`launch/semantic_sim.launch.py` L134–147）。它的 ADE-150 后验可以作为 YOLO-World 之外的第二种判别信号，代价很低；但第 4 节记录的前序负结果说明不能指望它单独起作用。

---

## 2. 必要性：已发表的失败分解

### 2.1 文献数字【核】

口径差异很大，下表注明分母，并注明是否把漏检（FN）混在一起。

| 来源 | 设置 | 数字 | 口径 |
|---|---|---|---|
| Gervet 等，*Navigating to Objects in the Real World*（Science Robotics 2023；arXiv 2212.00922）Table S3–S4 | 模块化学习，仿真基准 | 失败占全部回合 18.6%，其中**分割错误 10.1%**（约为失败的 54%），导航网格错误 5.5%，探索失败 3.0%；6 个真实家庭中分割错误 0/6，深度传感器错误 5/6 | 用 GT 分割替换来隔离误差，FP 与 FN 合计。作者指出，仿真里分割错误多，是因为扫描重建让物体难以辨认。 |
| ESC（ICML 2023）Table 4 | HM3D | Detection error：ESC 40.8%、GoW 40.6%（占全部回合）；ESC 总失败约 60.9% | "看见没检出"与"未出现却以为检出"合计 |
| VoroNav（ICML 2024）Fig. 8 | HM3D / HSSD | Detection 占失败：HM3D 43.9–49.2%，HSSD 28.3–32.1%（四种方法） | 错认与漏看合计 |
| OpenFMNav（NAACL 2024 Findings）Fig. 3 | HM3D 子集 | Detection（"mistakenly identifies a wrong object as the goal"）占回合 15.2%；碰撞 10.7%、探索 18.7%，合计失败 44.6%，**错认约为失败的 34%** | 仅错认 |
| TriHelper（IROS 2024）Table II | HM3D | 基线检测失败占回合 16.95%（SR 0.505，约为失败的 34%）；加 VLM 复核后为 13.90% | 以误识别为主 |
| OneMap（ICRA 2025）Table II | HM3D 单目标 | 无共识过滤时 FP 率 26.6%，有过滤时 19.5% | 作者称"false positives are a considerable source of error" |
| ApexNav（RA-L 2025）§V-C Fig. 7 | HM3Dv1/v2、MP3D | "False Positive cases account for over 11% across all datasets" | 停在错误物体附近；分母为全部任务（【推】依据 Fig. 7 的类别包含 Success） |
| BeliefMapNav（NeurIPS 2025）App. A.7 Fig. 8 | HM3D | **FP 占失败 44.30%**，FN 4.02%（检测相关合计 48.32%）；该方法已用 GPT-4o 复核 | 区分了 FP 与 FN |
| VLFM（ICRA 2024） | HM3D/MP3D | 论文**没有** FP 失败分解；只报告 14.6%/9.6% 的回合因需要上下楼而失败 | — |
| Habitat ObjectNav Challenge 报告 | — | 本次没有检索到含 FP 分解的官方挑战报告 | 未找到，不作引用 |

【推】小结：在零样本开放词汇 ObjectNav 里，单列"错认目标"的研究给出的数字，大约是失败的 1/3 到接近一半（OpenFMNav 约 34%、TriHelper 约 34%、BeliefMapNav 44%），或者全部回合的 11–27%（ApexNav、OneMap）。即使加了 VLM 复核，这个比例仍然很高（BeliefMapNav）。所以"提交前抑制误检"在文献里是公认的痛点。但这也意味着它是热门方向，参见第 1 节。

### 2.2 结合本项目 G1【核】

数据来自 G1 README 的表 1、表 2，以及 G2a 的排序回放：

- OVN-B 与 OVN-F 各 12 回合，各成功 5 次。7 次失败中，`outside_radius`（错发布）各 5 次；其余为 OVN-B 的 1 次输入失效和 1 次同实例视线失败，以及 OVN-F 的 2 次输入失效。**错发布占失败 5/7（71%）**；排除输入失效之后，OVN-B 为 5/6，OVN-F 为 5/5。
- 三个臂合计 28 回合、25 次发布，其中 11 次错发布：9 次是电视柜被检测为 desk/table，2 次在卧室床尾。这 9 次大多发生在约 40 仿真秒，当时只有 1–2 个候选（G2a 审核结论）。
- OVN-B（≥2 个独立视角、证据 ≥1.0）与 OVN-F（≥3 帧、平均分 ≥0.3）在错发布上没有差别（【核】`instance_map.py` L66–71 与 G1 表 1）。也就是说，**用同一词表多看几次、多算几个视角，修正不了一致性偏差**。这一点与 SG-Nav 的置信累加、RTNav 的"三视点确认"构成直接对照。

【推】判断：

1. 在本系统里，没有验证机制时，错发布是**首要失败模式**，比例高于文献里的通常水平。原因可能是低视角下电视柜与桌子外观混淆，也可能是开发场景本身的特点；目前还不能区分。
2. 但"拒绝错误目标"不等于"成功"。G2a 记录 CoffeeTable 在各种词表下都几乎检测不到。所以 table_rule_start_3 拒绝电视柜后，最可能的结果是"无发布"而不是成功。在开发场景上，VbC 的可验证收益主要是 **WPR 下降**；SR 能否上升，取决于真目标在拒绝后能不能被检出，需要在新场景上验证。论文必须把 WPR 与 SR 分开报告。
3. G2e 的代价已经出现：电视柜误检 38 条中接受 0 条，但 table 真目标在 τ=0.3 时只接受 19/54，chair 在 d≤2.5 m 时只接受约 63–69%。**接受真目标这一侧是 VbC 能否提升 SR 的瓶颈**，正好与 TriHelper 作者承认的"屏蔽假目标导致找不到真目标"相呼应。

---

## 3. 在线还是离线：代码核对【核】

结论：**OVN 管线边探索边在线建实例图，并在线决策；没有"先建图后导航"的阶段。**

| 环节 | 代码事实（当前工作树） |
|---|---|
| 启动 | `launch/semantic_sim.launch.py` L158–162：当 `query_backend:=ovn` 时，把 `ovn_sim.launch.py` 和建图、Nav2 一起启动；`launch/ovn_sim.launch.py` L24–34 同时拉起检测、实例图、任务管理三个节点。GA-BSVM 继续并行建体素图，只是把它的 `/text_query` remap 掉（`semantic_sim.launch.py` L134–137）。 |
| 检测 | `runtime/ovn/detector.py` L112–118：RGB 与 Livox 近似时间同步；L127：0.2 s 定时器（5 Hz）调用 `process`；L135–151：取有历史 TF 的最新配对；L163：YOLO-World 推理；L182–192：把框内点抬升并做 DBSCAN（`lift`，L59–71）；L193：发布 `/ovn/observations`。该节点不等查询，启动即持续运行。 |
| 实例图 | `runtime/ovn/instance_map.py` L83：订阅观测；L85–91：每条消息调用 `update` 增量关联并重发 `/ovn/instances`；L21–72：同类 XY <0.6 m 或 3D IoU >0.1 则合并，统计视角与证据，计算 `publishable`。 |
| 任务管理 | `runtime/ovn/task_manager.py` L71、L95–97：实时接收实例列表；L75–76、L89–93：实时接收 Nav2 全局代价图；L121–129：收到查询后进入 LOOK_AROUND；L214–226：从实时代价图取前沿，发给 `/navigate_to_pose`；L307–312：在 LOOK_AROUND/EXPLORE 中每 1 s 检查，出现可发布实例就取消当前探索动作，转入 CHECK；L315–320、L249–266：选最近的可发布实例，发布 `/query_target_pose` 和 `/goal_pose`；L301：探索预算 240 仿真秒。 |
| 提交后 | L292：进入 APPROACH 后 `tick` 直接返回，实例图虽然继续更新，但**不再重新评估所选实例的语义**；L268–270、L280–283：只有接近点不可得或 Nav2 两次失败才拉黑。**当前没有任何语义验证步骤。** |
| 实验流程 | G1 README：先进行 15 仿真秒暖机，然后发一次查询。暖机期间检测已在运行，所以查询时地图里可能已有少量实例，但这不构成单独的建图阶段。 |

【推】对论文写法的影响：可以如实写"online exploration with an incrementally built 3D instance map"，与 VLFM、ApexNav、OneMap 属于同一范式。之前 T3′ 的 GA-BSVM 管线不探索，是"站定观察→查询"（G1 中 T3′ 基线的 `no_target` 大多来自这一点）。在论文里要把两者分开，不能把 T3′ 的结果当作同一流程的基线。VbC 应插在 L315–320 的"选中实例"和 L265–266 的"发布"之间。

---

## 4. 旧工作的复用方式

### 4.1 `STATIC_CONFIRMATION.md` 与 VbC 的关系（重点）

【核】静态确认的内容如下：

- **触发**：策略为 `none/always/age/age_quality`（`runtime/target_confirmation.py` L8、L39–59）。日常默认为 `age`。
- **动作**：原地等待至少 2 份请求之后采集的源，并做有限转向，累计 0.6 rad 就停（文档"发布前预算与四臂"；`ConfirmationPolicy.max_turn_rad`，L29）。**不移动到新视点。**
- **判据**：在 GA-BSVM 体素层面，用新源的类别方向、新注入量 ≥0.5、覆盖代理 ≥0.5、目标类支持 ≥0.4 且为主类来确认；目标类支持 <0.25 且其他类占主导则拒绝（L155–171）。
- **预算**：总计 30 仿真秒 / 90 墙钟秒，每个候选 12 秒，最多 10 份源、2 个候选。拒绝后换下一个候选，**不继续探索**（当时管线也没有探索）。
- **实测**：20261110 的开发 6 条中有 3 次实际复查，**0 次正确候选通过**。`always` 臂把墙面误目标确认了，table 的两个真候选被拒；T3 开发门 NO_GO，正式 0/90（【核】`20261110_有预算目标发布验证/README.md`）。

【推】两者的关系：

| 维度 | 静态确认（旧） | VbC（新） |
|---|---|---|
| 问题定义 | 发布前有界复查（同类） | 发布前验证（同类） |
| 证据来源 | 同一 SegFormer 闭集后验，体素区域 | YOLO-World，**更换为扩大的干扰类词表**，实例级 |
| 视点 | 原地，最多转 0.6 rad | **移动**到 2.5–4 m 的验证视点 |
| 拒绝后 | 换下一个候选（最多 2 个）后结束 | 拉黑，继续前沿探索 |
| 结果 | 开发 NO_GO；"确认"了墙面误目标 | 离线 G2e：电视柜误检 0/38 被接受；真目标的接受率仍不足 |

所以二者是**同一问题的两次迭代**，VbC 不是全新方向，论文必须正面交代。建议写法：

- **作为动机和消融**：静态确认的负结果，加上 OVN-B 与 OVN-F 无差异，共同支持一个可检验的主张：**"在原有类别空间里复看或累加，修正不了一致性语义偏差；有效的验证必须改变假设空间或视点。"** 消融臂可以设为：V0 原地复看（≈静态确认的思想）、V0 移到验证视点、V2 原地、V2 移到验证视点（完整 VbC）。这样能把"换词表"和"换视点"的贡献拆开。
- **复用实现语义，不复用判据**：`ConfirmationPolicy` 与 `QueryCoordinator` 的累计预算、更换候选不重置预算、输入失效暂停、`confirmed/rejected/no_new_regional_support/预算耗尽/输入失效`等终态命名，可以直接用于 VbC，使两代结果的口径一致。体素覆盖、类别支持阈值不适用于实例级 YOLO 证据，不应搬用。注意 OVN 任务管理器目前**没有**接入 `QueryCoordinator`（`task_manager.py` 是独立状态机）。

### 4.2 其他组件

| 组件 | 复用方式【推】 | 依据【核】 |
|---|---|---|
| **GA-BSVM Dirichlet 体素融合**（`FUSION_EVIDENCE_BUDGET.md`） | 降为**系统组件或可选第二意见**，不作主创新。可选：用它的 SegFormer ADE-150 后验在候选 AABB 内做异模型复核，作为 VbC 的一个消融或增强臂。论文中最多用一段说明，并引用作者已有的结论"不能单独作为核心算法贡献"。 | `GA_BSVM_CONTRIBUTION_BOUNDARIES_20261105.md` 结论段；T1 中 GA 与等源平均的 mIoU7 差 −0.066 pp，CI [−0.275, 0.091]（`20261110_有预算目标发布验证/README.md`）；它在 OVN 启动中仍在并行运行（`semantic_sim.launch.py` L134–147）。 |
| **实例级有界视角证据（OVN-B）** | 作为**基线臂**（"多视角计数式门控"），与 RTNav 的三视点确认、SG-Nav 的累加同类，用于证明"计数不等于验证"。 | `instance_map.py` L56–71；G1 中 OVN-B 与 OVN-F 无差异。 |
| **公平对比协议**（`DOG_FAIR_COMPARISON_PROTOCOL_20261108.md`） | **评测方法学**：七个指标中的 WPR（错误目标发布率）应成为 VbC 的主指标之一；固定失败流水账（含 `WRONG_TARGET`、`CORRECT_ABSTAIN`）、全部尝试入分母、场景级 bootstrap、配对差。 | 协议第 8 节。 |
| **预注册**（`DOG_OBJECT_RETRIEVAL_PREREGISTRATION_20261108.md`） | **评测方法学**：在新场景下载或启动前冻结词表、margin 阈值、验证距离和预算，与 G2f 的冻结步骤衔接。论文中可以写"preregistered held-out scenes"，这是一个在当前文献里少见的严谨性卖点。 | 预注册 §6–§8 的冻结和排除记录方式。 |
| **v5 接触审计** | **评测方法学（安全性）**：报告"0 禁止接触"。注意它只是模型级的支撑面豁免，严格安全仍为 UNVERIFIED，论文中不能写成安全证明。 | `INDOOR_GAZEBO_BENCHMARK.md` 维护入口；T3′ 正式 47/47 覆盖、0 禁碰。 |
| **独立 GT 验收**（`task_acceptance.py`） | **评测方法学**：成功判定与 Nav2 SUCCEEDED 分开，检查同实例距离、视线、停稳。这是 ObjectNav 仿真基准通常没有的，可以写进 evaluation protocol。 | 同上；G1 沿用该合同。 |
| **阶段失败分解** | **评测方法学 + 结果呈现**：VbC 需要把"无发布、错发布、验证拒真、验证后导航失败"分开列出，用于展示第 2.2 节所说的 WPR 与 SR 的权衡。文献中 BeliefMapNav、ApexNav 等只给饼图，本项目的逐回合流水账更细。 | G1 表 2、T3′ 报告。 |
| **FAST-LIO / LiDAR→相机投影 / Nav2 / Goal Bridge / 批次执行器** | **系统基础**，在系统一节描述，不作贡献。批次执行器"所有尝试入账、发出目标后不重试"的规则写进实验协议。 | `detector.py` L82–83 复用 GA-BSVM 的解析和投影；`INDOOR_GAZEBO_BENCHMARK.md` 模块表。 |
| **经验教训** | (1) 同模型复看无效（静态确认、OVN-B 与 OVN-F）；(2) 全程扩大词表会损失召回（G2a）；(3) 近距离验证不一定更好（G2e）；(4) G1 没保存影像，导致卧室错发布无法归因，G3 必须保存裁剪图、逐帧框和点簇。 | 决策记录 G2a、G2e 审核结论。 |

---

## 5. 局限

- 文献覆盖面：重点核读了 VLFM、SG-Nav、UniGoal、CogNav、TriHelper、OneMap、ApexNav、BeliefMapNav、AECNav、RTNav、ZONDA、RefBeliefNav、Gervet、ESC、VoroNav、OpenFMNav、CoW 的相关章节；IEVE、PInVerify、ECMR 2025 的 Bajpai 等只读了摘要或检索摘要。2026 年的预印本（AECNav、RTNav、ZONDA、RefBeliefNav 等）尚未经同行评审。
- 会议/期刊信息：VLFM、SG-Nav、ApexNav、BeliefMapNav、MSGNav、WMNav、InstructNav、CoW、L3MVN 的出处，交叉参考了 AECNav Table I 的标注；其余按论文首页或常见引用填写，没有逐一核对官方论文集。
- ApexNav Table IV 的数字由 PDF 文本解析得到，列对应关系有轻微不确定，引用前请对照原表。
- 本文没有运行任何实验，G1/G2a/G2e 的数字均直接取自批次 README。G2f 尚未产出。

## 参考文献

1. Yokoyama et al., VLFM: Vision-Language Frontier Maps for Zero-Shot Semantic Navigation, ICRA 2024. https://arxiv.org/abs/2312.03275 ；代码 https://github.com/bdaiinstitute/vlfm （`vlfm/policy/base_objectnav_policy.py`，`vlfm/mapping/object_point_cloud_map.py`）
2. Gadre et al., CoWs on Pasture, CVPR 2023. https://arxiv.org/abs/2203.10421
3. Zhou et al., ESC: Exploration with Soft Commonsense Constraints, ICML 2023. https://arxiv.org/abs/2301.13166
4. Yu et al., L3MVN, IROS 2023. https://arxiv.org/abs/2304.05501
5. Wu et al., VoroNav, ICML 2024. https://arxiv.org/abs/2401.02695
6. Kuang et al., OpenFMNav, NAACL 2024 Findings. https://arxiv.org/abs/2402.10670
7. Long et al., InstructNav, CoRL 2024. https://arxiv.org/abs/2406.04882
8. Yuan et al., GAMap, NeurIPS 2024. https://arxiv.org/abs/2410.23978
9. Yin et al., SG-Nav, NeurIPS 2024. https://arxiv.org/abs/2410.08189 ；https://github.com/bagh2178/SG-Nav
10. Yin et al., UniGoal, CVPR 2025. https://arxiv.org/abs/2503.10630
11. Liu & Xu, CogNav, ICCV 2025. https://arxiv.org/abs/2412.10439
12. Zhang et al., TriHelper, IROS 2024. https://arxiv.org/abs/2403.15223
13. Busch et al., One Map to Find Them All (OneMap), ICRA 2025. https://arxiv.org/abs/2409.11764
14. Zhang et al., ApexNav, IEEE RA-L 2025. https://arxiv.org/abs/2504.14478 ；https://github.com/Robotics-STAR-Lab/ApexNav
15. Zhou et al., BeliefMapNav, NeurIPS 2025. https://arxiv.org/abs/2506.06487
16. Gervet et al., Navigating to Objects in the Real World, Science Robotics 2023. https://arxiv.org/abs/2212.00922
17. Chang et al., GOAT: GO to Any Thing, 2023. https://arxiv.org/abs/2311.06430
18. Lei et al., Instance-aware Exploration-Verification-Exploitation (IEVE), CVPR 2024. https://arxiv.org/abs/2402.17587
19. Liu et al., AECNav: Active Evidence Consolidation, arXiv 2026. https://arxiv.org/abs/2608.10817
20. Lee et al., RTNav: Towards Real-Time Zero-Shot Object Navigation, arXiv 2026. https://arxiv.org/abs/2608.26496
21. Liang et al., ZONDA, arXiv 2026. https://arxiv.org/abs/2607.21025
22. Huang et al., Have You Seen It Clearly? (RefBeliefNav), arXiv 2026. https://arxiv.org/abs/2610.15375
23. Lan et al., Hierarchical Fast–Slow ReAct Agent for ZS ObjectNav, arXiv 2026. https://arxiv.org/abs/2608.09816
24. An et al., SER-Nav: Semantic Evidence Regulation via Relational Bias, arXiv 2026. https://arxiv.org/abs/2606.10348
25. Fang et al., SR-Nav, arXiv 2026. https://arxiv.org/abs/2603.18443
26. Liu et al., NavProbe, arXiv 2026. https://arxiv.org/abs/2609.27526
27. Jiang, PInVerify: An Offline Embodied Benchmark for Active Instance Verification, CVPR 2026 FMEA Workshop. https://arxiv.org/abs/2605.30639
28. Bajpai et al., Uncertainty-Informed Active Perception for Open Vocabulary ObjectNav, ECMR 2025. https://arxiv.org/abs/2506.13367
29. Wang et al., Rethinking the Embodied Gap in VLN (VLN-PE), ICCV 2025. https://arxiv.org/abs/2507.13019
30. Habitat-Lab ObjectNav HM3D 配置（相机高度 0.88 m）. https://github.com/facebookresearch/habitat-lab/blob/main/habitat-lab/habitat/config/benchmark/nav/objectnav/objectnav_hm3d.yaml
31. 本项目内部记录：[决策记录](DOG_MAIN_INNOVATION_DECISION_20261113.md)；[G1](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261113_G1_开放词汇实例探索原型/README.md)；[G2a](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261113_G2a_词表与排序回放/README.md)；[G2e](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261113_G2e_验证规则离线评估/README.md)；[有预算目标发布验证](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261110_有预算目标发布验证/README.md)；[静态确认](../STATIC_CONFIRMATION.md)；[公平对比协议](DOG_FAIR_COMPARISON_PROTOCOL_20261108.md)；[预注册](DOG_OBJECT_RETRIEVAL_PREREGISTRATION_20261108.md)；[GA-BSVM 贡献边界](GA_BSVM_CONTRIBUTION_BOUNDARIES_20261105.md)；[Indoor benchmark](../INDOOR_GAZEBO_BENCHMARK.md)。
