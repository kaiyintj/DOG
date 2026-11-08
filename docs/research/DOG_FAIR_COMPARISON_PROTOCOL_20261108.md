# DOG 三维语义建图与目标导航公平对比协议

日期：2026-11-08，Asia/Taipei。状态：**协议与缓存准备核查完成；新实验未执行**。

本轮用户请求是检查真实代码、已有数据并制定协议。交接文件仅为历史证据索引，其中旧的“下一步”不构成本轮执行指令。本轮不训练、不下载模型、不重推理、不重建地图、不运行 Gazebo/ROS/Nav2、不发布目标、不修改冻结融合核心。

当前可作公平比较的是共同输入下的平均、递归 Bayes 与 GA-BSVM，以及单独的先验匹配诊断；现有证据不支持 GA-BSVM 普遍优越。最值得检验的是**语义前端适配能否改善类别与局部目标定位，以及这些改善能否通过不放宽安全规则的目标决策传递**。这是待检验假设，尚无新模型结果；普通监督适配本身也不自动构成 SCI 方法创新。

## 1. 证据基础与论证边界

本文件将 researchwrite 的事实表、论证图及章节契约合并保存在既有研究目录，不另建完整开题报告工程。任务仅为比较协议，不生成论文正文或 DOCX。

| 编号 | 已核查事实及来源 | 证据边界 / 对本协议的影响 |
|---|---|---|
| F1 | 工作树 main，HEAD `d3270870c5ad8b0e5179cab87bb9e4ae16abb6f6`，大量原有未提交修改；17 个冻结文件与办公室归档字节相同。[本轮核查](raw/dog_protocol_preflight_20261108.json) | HEAD 不能单独代表实际算法版本；不覆盖用户修改。 |
| F2 | 卧室与办公室各有64份选定观测缓存，四方法地图分别12503、20148格，均为8维有效概率；指定数据根目录只发现这两个场景，厨房3864514494缺失。[本轮核查](raw/dog_protocol_preflight_20261108.json) | 两场景已参与多轮分析，均只作开发/历史诊断；不能再称新盲测。存在性检查不代表全部原始数据重新解码验收。 |
| F3 | 办公室平均/GA-BSVM的固定七类mIoU为28.0656%/27.3117%，NLL为0.816996/1.325412。[历史正式结果](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261105_独立办公室1ada7a0617冻结四方法验证/README.md) | GA-BSVM尚无一般精度或校准优势；卧室微小正向差异不能抵消独立办公室负结果。 |
| F4 | 12帧144个RGB人工点中112有效，95七类、17 other；Phase B仍未完成。[标签来源审计](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261107_七类12帧独立RGB点级语义评估/label_source_audit_20261107/README.md) | 用户声明RGB-only且来源链已核对，但无第二人独立验收；定向采样混入旧错误案例。不是稠密2D mIoU或无偏泛化测试。 |
| F5 | Gazebo厨房有3841格共享地图、平均/full概率、weight_sum、32源身份及局部17774个visual三角面。[缓存](raw/dog_protocol_preflight_20261108.json) | 可准备离线查询适配；局部GT不能证明整个世界目标不存在。 |
| F6 | 在线查询是类别/颜色别名解析，XY空间簇，无持久实例ID；当前checkpoint实际接受chair/table/shelf/bed，拒绝floor/wall/door/other。[profile](../../semantic_mapping/runtime/semantic_profile.py)、[query](../../semantic_mapping/runtime/query_target.py) | 七类语义评价不等于七类都可导航；不设计“第二把椅子”“指定ID”“任意自然语言”作为已支持接口。 |
| F7 | 原XY簇中心可落在椅子间隙；固定26邻接历史9片中7片定位正确、2片为table误报，且同椅碎裂。[历史局部表示核查](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_26邻接候选与同侧几何核查/README.md) | 26邻接仅是冻结离线局部基线，未接入生产；不重开候选算法/代表点/阈值搜索。 |
| F8 | 10月3日有12次调试、1次完整通过；流程和条件变化，部分原日志已删。[导航历史](/home/yk/ws/src/semantic_mapping/docs/results/indoor_gazebo_20261003/README.md) | 只证明一次功能可行，不能当匹配成功率；原点误差不能混入表面定位误差。 |
| F9 | 原B1补采、RSEM及既有启发式候选已STOP；Nav2安全未验收。[项目状态](../PROJECT_STATUS.md) | 不用旧路线再次补采/调参寻找成功。状态文档中旧“人工0”段落是历史快照，以F4最新审计为准。 |
| F10 | 官方外部实现及本地SemanticFusion改编历史已核查。[外部方法证据](raw/dog_baseline_sources_20261108.md) | 公开代码、本地运行、原论文完整复现是不同等级。 |

论证顺序：共同输入的融合差异 → 独立前端适配效应 → 地图目标候选效用 → 安全条件满足后的实际导航。每一层都允许得到零收益或负结果。替代解释包括本体差异、覆盖缺失、空间归属、先验锐度及导航几何；不得将这些统一解释为融合算法收益。

章节契约：第2–4节只规定方法与公平条件；第5–8节规定真值、分母和统计，不报告未做的结果；第9–11节区分当前入口、缺口和下一步。核查只证明文件/接口边界，不升级为运行验收。

## 2. E0–E3：明确因素、名称和归因

| 实验臂 | 前端 | 时间融合 | 当前状态 |
|---|---|---|---|
| E0 | 原ADE20K SegFormer B0，150→冻结8类映射 | 共同源—体素后验的等源算术平均 | 两个ScanNet++及Gazebo厨房已有缓存 |
| E1 | 与E0同一前端缓存 | 原GA-BSVM完整冻结实现 | 对应历史融合B2；已有缓存 |
| E2 | 同一B0骨干初始化，室内七类+other适配，8通道 | 与E0相同平均规则 | 无本协议合格checkpoint/训练划分，待准备 |
| E3 | 与E2同一checkpoint和后验缓存 | 与E1相同冻结GA-BSVM | 待E2与共同缓存就绪 |

七类适配必须保留other通道；ignore=255仅表示无法评分/不参与监督，不能把other当ignore，也不能只对七类重新归一化。地图未观测是独立状态，不等于预测other；运行时第8通道名`unknown background`按既有本体导出为other，禁止由此把未知区域当free。

对每个源t、体素v，历史共同帧后验为 `p_tv = sum_i(q_i p_i)/sum_i(q_i)`；E0/E2为 `mean_t(p_tv)`，并非对所有点直接平均，也非完全无质量前处理。E1/E3保持原帧证据`min(N,3)*mean(q)`、源身份去重、时间支持、Dirichlet先验及总证据限制。原静态参数：0.1m体素，prior=1，strength=1，decay=1，max_frame_evidence=3，source_history_size=32，max_total_evidence=200，时间参考0.1s；其它参数整体沿用冻结配置，不择项修改。

为隔离2×2效应，**主离线协议所有臂复用原前端得到的q_ref、共同源接纳账本及空间键**，只替换每点语义后验和时间融合规则。q_ref含原语义熵，必须在论文中披露“原前端参考质量条件下的受控对比”；不能称完整E2/E3原生在线表现。另一个未来的部署一致性补充可让q按适配后验自然变化，但要单独命名、同前端臂共享q、重新报告变化；不能混进主表或归因为GA-BSVM贡献。冻结融合核心无需修改，离线适配器从既有接口提供相同质量输入。

固定四个主要差值：`E1−E0`（原前端融合收益）、`E3−E2`（适配后融合收益）、`E2−E0`（平均融合下前端收益）、`E3−E1`（GA-BSVM下前端收益）。交互项为`(E3−E2)−(E1−E0)`。NLL/误报等越小越好的指标统一反向解释。若仅E2/E3改善，而E1不胜E0、E3不胜E2，则结论是前端适配有益，**GA-BSVM贡献未成立**；E3优于E0不能隔离任何一个因素。

名称隔离：历史“融合B0/B1/B2/B3”对应平均/递归Bayes/GA-BSVM/匹配先验平均；本协议用`F-AVG/F-RBU/F-GA/F-MATCH`。历史“目标排序B1”、26邻接“B1”、已STOP的“B1补采路线”分别是不同实验，禁止互相代称。E0的模型名B0也不是融合B0编号。

## 3. 所有臂必须共享什么

| 项目 | 冻结要求 |
|---|---|
| 观测 | 同一RGB、深度或LiDAR、IMU、时间戳、相机内参/外参、畸变处理、裁剪/缩放/后验插值、点采样、源顺序和时间预算。E0/E1共享一次推理，E2/E3共享一次推理。模型输出差异是受控因素。 |
| 位姿 | ScanNet++共同已对齐COLMAP位姿；Gazebo共同录制FAST-LIO轨迹与TF。均不得一方用GT一方用估计。GT位姿只用于评分；ScanNet++不构成FAST-LIO或真实LiDAR投影验收。 |
| 空间关联 | 同一float32端点与`floor(x/0.1)`键、原点、过滤、ROI、保留策略和源身份接纳；不为某臂补洞、软关联、邻近投票或更多观测。 |
| 概率 | 相同类别顺序、数值下限、归一化检查；未覆盖显式标记。地图评分用各方法原概率；目标读出按第7节统一处理先验，不混用。 |
| 评价 | 测试场景、帧/点、GT映射、ignore和多标签规则、覆盖域、空间容差、所有失败分母在看新分数前冻结。 |
| 查询 | 同一查询文本、机器人起点、同一候选生成/准入/排序/代表坐标规则；最多尝试2个候选；相同确认预算。主离线实验confirmation=none，明确为固定地图查询，不能冒称默认age确认的在线成绩。 |
| 导航地图 | 主任务效用表使用同一独立冻结的导航几何地图、相同已观测floor支持/净空证据、未知mask和全局/局部costmap策略。不得让各臂同时更换导航地图。当前共用旧E1地面快照只能作条件化离线诊断，不能证明方法无关可通行性。 |
| 控制 | 同Nav2版本、规划/控制器、足迹、膨胀、速度限制、超时、TF、Goal Bridge、安全门和观测截止点。闭环路径分叉后的实测位姿必然不同，只要求相同初始条件和定位算法，不能宣称整条闭环输入完全相同。 |
| 资源 | 同硬件、线程、精度和预热；前端、融合、查询、规划、执行分别计时。压缩NPZ体积不是运行内存，CPU/GPU边界不同不作速度优胜比较。 |

完整系统中让各方法自行生成导航地图只可作为另表工程对照：这违反主表的“同导航地图”条件，收益不能再归为纯目标检索/融合。GT collision或oracle语义不得成为正式导航输入。

## 4. 外部基线可复现性与比较层级

| 方法 | 当前证据 | 允许的比较与缺口 |
|---|---|---|
| F-RBU：递归Bayes | 本地`ClassicalPool`实现：同p_tv截底1e−12、归一化、log累积再归一化；均匀先验。两个ScanNet++已有缓存。 | 现在可列共同体素/共同接纳输入的算法基线；去重也共享，因此不能将去重作为E1独占收益。**不是完整SemanticFusion复现**。[代码](../../semantic_mapping/offline/compare_classical_fusion.py) |
| F-MATCH：匹配先验平均 | `(1+S_GA*P_AVG)/(8+S_GA)`已有缓存。 | 隔离先验/浓度效应，借用GA浓度，属于诊断读出，不能称独立可部署算法。必须与原始平均同时展示。 |
| ConvBKI | 官方NeuralBKI层支持已对齐XYZ+K维概率，公开MIT实现；BKI_ROS默认SPVCNN/LiDAR/位姿、ROS1链。[源码](https://github.com/UMich-CURLY/NeuralBKI/blob/main/Models/ConvBKI.py) | 未来可作共同观测的空间融合后端：共用输入点和离散网格，核传播是方法因素，不能要求传播支持与硬体素完全相同。需室内8类适配、隔离训练/验证、核参数与本地数值验收。无现成合格室内权重；固定手工核不得冒称完整学习版。 |
| SemanticFusion改编后端 | 本地编译产物与历史GPU报告确实存在；统一SegFormer、给定COLMAP、CRF关闭、64语义帧+1079几何帧。[历史报告](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261103_SemanticFusion统一前端对比/README.md) | 可单列表面建图模块对照；它用256×192去畸变输入和额外几何帧，不进入E0–E3严格同关联表。历史平均39.482%高于GA33.048%及该改编29.210%，不能择去平均；不与原稀疏0.1m精确查询表拼数值。 |
| 完整SemanticFusion | 官方RGB-D+ElasticFusion+Caffe+Bayes；旧CUDA/OpenGL依赖、非商业许可。[作者仓库](https://github.com/dyson-robotics-lab/SemanticFusion) | 原CNN+SLAM未本地完整复现；改编替换Caffe不等于复现原模型。Gazebo当前camera不是稠密RGB-D，不能将LiDAR投影悄称原生深度。原生完整系统属于异传感器/定位/表示系统对照。 |
| Kimera-Semantics / 完整Kimera | 前者为ROS1/Voxblox语义TSDF/mesh，支持深度+语义图/语义点云和TF；完整Kimera另有视觉惯性前端。[模块](https://github.com/MIT-SPARK/Kimera-Semantics)、[系统](https://github.com/MIT-SPARK/Kimera) | 当前无本地跑通证据。给共同位姿/深度/预测语义可比建图模块，但TSDF关联不等同DOG硬体素；默认硬标签彩色点云不保证能原样消费8维软概率。完整系统另表；demo GT语义只可作oracle。 |

外部方法必须记录版本、改编补丁、传感器/位姿来源、全部几何与语义帧数、学习数据、参数选择、类别映射和运行日志。方法不支持某输入应填“未实现/未验收”，不是0分。ConvBKI传播区与观测区分开：主共同观测域检验融合，全固定GT域检验覆盖/外推并计入新增FP，不能用各自覆盖域掩盖错误。

更详细的一手链接、许可和依赖边界见[核查附录](raw/dog_baseline_sources_20261108.md)。本轮未安装或运行外部方法。

## 5. 场景划分、监督来源和样本数

**不存在通用“达到N个场景即可支撑SCI”的门槛。** 以下是资源规划下限，不是假定效应量的功效结论。像素、体素、帧及重复seed均不能代替独立场景。

| 阶段 | 计划数量与单位 | 当前缺口 |
|---|---|---|
| 缓存最小版本 | 已有2个真实场景用于历史地图比较；1个Gazebo厨房地图、chair/table两次类别查询用于候选协议。独立新场景数=0。 | 可以验证评分流程和失败分母，不能给泛化显著性。 |
| 前端适配准备 | 至少6个训练场景、2个验证场景作为小规模起步；按物理房间/会话家族隔离。类别缺失或监督量不足则停止，不以6+2保证训练有效。 | 当前没有经本协议验收的训练划分/8类mask/训练入口。旧两场景可归开发，但不得再进入新测试。 |
| 真实场景正式比较 | 预注册至少10个全新测试场景，至少3种室内类型；七类各在至少3个独立测试场景有GT支持。每场景固定64语义帧。 | 指定目录当前0个新盲测场景；不足时只报pilot，不宣称一般化。 |
| 独立2D评价 | 与上述测试场景一致，建议每场景预抽10帧；有合格独立稠密标签才报dense mIoU。低标注预算方案每帧20个均匀点，共2000点，只报抽样点指标。 | 不要求本轮再标注；官方3D投影只能作为派生标签符合率，不能替代独立可见像素真值。现有112点仍保留为诊断。 |
| Gazebo目标导航 | 正式计划至少5个独立布局，覆盖至少3类室内结构；每布局4种任务×5个固定seed=20任务块，共100块/方法，四臂400次预定尝试。 | 现在只有Small House已接入；同房间换起点、no_bed变体和seed不算独立布局。每类任务是否可构成须在新预测前由GT/资产登记确定。 |

训练/验证/测试按**场景**划分，同一房间的RGB、邻帧、深度、mesh投影和任何派生标签必须同归一组。测试GT不得用于训练、早停、超参、温度、类别别名/核学习、查询阈值、候选选择或场景替换。训练和验证可以使用官方3D投影监督，但要标注为派生监督，固定遮挡/匿名/无效深度屏蔽并做训练侧质量检查。测试不做自训练或测试时微调。

历史三维GT中`office chair→other`和`REMOVE`处理不改写；主历史表继续旧映射。新前端适配需要一份显式版本化的室内本体（如office chair是否属于chair），只依据类定义/训练验证信息冻结，在新测试四臂上一致执行。新本体结果另表，不能拿旧28.0656%对新口径得分宣称提升。新2D/3D标签规则需可对应，other、ignore、unobserved严格区分。

正式实验前用开发/验证场景的**场景级配对差异方差**与预定最小有意义效应估算样本数；若需要多于10场景或5布局，应在揭盲前修订批次。无可靠方差时10场景只为预注册pilot规模，置信区间过宽则如实结论不确定，不追加有利场景补显著性。L1/L2训练随机种子计划固定7/17/27，E2/E3每个种子共享checkpoint；不能选测试最佳seed代表适配模型。L3为控制运动预算，预先固定训练seed=7的checkpoint用于E2/E3，故仍是四臂共400次预定尝试；L3不声称已评价训练随机性的影响。当前不执行这些训练。

## 6. 三层评价：真值、基线、实验单位与失败

| 层 | 必比方法 | 真值与指标 | 单位、失败及边界 |
|---|---|---|---|
| L1 二维语义 | 原前端F0与适配F1；E0=E1、E2=E3在这一层完全相同，不重复当四个独立结果 | 独立可见RGB标签：各类IoU/precision/recall、7类macro、8类混淆、other→目标FP、NLL/Brier；稀疏点方案报点准确率/点混淆，稠密mIoU=N/A。3D投影标签结果单列“派生监督符合率”。 | 场景为推断单位，帧为场景内采样。损坏输入、模型失败、缺类和ignore全记账。不能只统计网络成功输出帧或只看七类正样本。 |
| L2 三维语义地图 | E0–E3，F-RBU辅助，F-MATCH诊断；ConvBKI就绪后另加；SemanticFusion/Kimera模块另表 | ScanNet++官方mesh分组标签，保持原匿名/多标签协议；全固定GT域7类mIoU、8类OA/混淆、逐类IoU、Coverage；共同覆盖单标签域NLL/Brier；纯GT格纠正/损伤；延迟与内存。Gazebo局部visual面积加权另表。 | 每场景×固定64帧为一单位；缺格记未观测FN，不最近邻补洞。无GT类逐类N/A并保留FP，固定7主汇总空类贡献0，另报有GT类均值，不能事后切换。多标签仍按原any-top1-hit，NLL/Brier排除并计数。 |
| L3 Gazebo类别目标导航 | 相同查询/导航地图下E0–E3；当前先做E0/E1离线候选；26邻接只另列历史表示控制 | SDF/visual完整实例登记用于目标位置，collision/独立GT轨迹用于净空、接近集合、路径与运动；7个指定指标见第8节，加碰撞/未知区侵入/停稳失败计数。 | 布局×任务×seed为配对块，布局是泛化单位。启动/输入失效、无候选、误目标、无合法接近点、规划失败、控制/安全失败、超时均保留。Nav2 SUCCEEDED不是目标正确或安全成功的充分条件。 |

L2历史精确体素查询沿用float32 `floor(x/0.1)`，不要把SemanticFusion历史最近表面0.10m容差混入。未来跨表示模块表使用同一预抽GT表面样本、固定距离容差和统一未覆盖规则，分别给全域及共同覆盖域；这些是另一评价协议，不在既有缓存主表中切换。

两个真实场景不是独立LiDAR–相机验收。12帧固定RGB点查询最终64帧地图含未来观测，不能称在线前缀预测。若未来评价在线前缀，只能用每个时刻之前的观测，单独预注册；本轮不重做。

## 7. 固定导航任务与共同查询读出

本项目主任务是**已建地图上的类别目标导航**，不是未知环境探索或开放词汇ObjectNav。允许的导航查询类为chair/table/shelf/bed；floor/wall/door/other留在语义评价，不强行作为导航目标。shelf正例必须先核定资产，不能把衣柜/鞋架按需要随意归类。

| 任务 | 在预测前固定的定义 | 评价方式 |
|---|---|---|
| T1 单目标 | 注册的完整任务区域内恰有1个查询类实例，并有已登记可观测输入。 | 要求定位该实例；未知GT区域不能拿来证明“只有1个”。 |
| T2 多同类 | 同区域至少2个查询类实例；查询只发类别，不指定ID。 | 任一符合共同任务条件的真实同类实例均可成功；GT实例ID仅用于评分去重。禁止GT选最容易的预测或把多个碎片当多个独立成功。 |
| T3 遮挡 | 类别实例在固定建图轨迹中曾被观察，查询时刻处于预定遮挡状态；遮挡帧/可见比例由GT投影与资产在预测前固定。 | 测地图记忆下类别定位；不临时主动补视角。全程从未被看见另列不可观测压力例，不能偷用GT补目标，不能混同T1常规成功率。 |
| T4 目标不存在 | 完整注册任务域内确无该类；例如核定后的no_bed版本，清除前次地图状态。 | 正确行为是拒绝/不发布。超时或死节点不是正确拒识；该类为支持类时才构成负例。无bed局部ROI不等于全Small House无bed。 |

固定seed `{7,17,27,37,47}`；每块四臂复用同一录制建图输入、相同起点、查询字符串与时间。实验顺序按同一seed随机排列四臂，记录实际启动姿态/时钟，不能以相同seed保证物理确定性。闭环前固定重置容差（建议XY≤0.02m、yaw≤2°，在开发布局验收），起点不达标记RESET_INVALID，保留所有启动尝试；不得为失败方法单独换起点。

共同读出规则：

1. E0/E2查询概率为算术平均；E1/E3按生产`get_evidence_probabilities`去对称先验后归一化。地图NLL仍用原后验，不能以查询分布替换。F-RBU用其原归一化乘积；F-MATCH不伪装另一独立地图。
2. 每格位置统一采用既有体素中心；共用冻结源接纳产生的`weight_sum`元数据作准入和簇权重。平均本身没有Dirichlet浓度，**不伪造alpha或宣称它有GA不确定性**。这是共同查询适配，不是新融合算法。
3. 复用生产规则：weight_sum≥2、查询概率≥0.25且argmax为查询类；XY连通半径0.45m、至少3格、簇总证据≥3、最多5000候选格，类范围上限沿用profile（chair2m/table4m/shelf10m/bed4m）。相同稳定key顺序解决并列；簇中心按min(weight_sum,10)加权。utility仍为0.8加权均值+0.2最大概率+0.08支持项−0.01机器人XY距离。
4. 各方法按**相同规则独立生成候选**，不能只在E1已有候选上评价所有臂，漏掉候选生成差异。首选检索在接近点门之前评分；最大2次接近点尝试逐次保存，最终发布和中间候选不混作一个指标。没有Nav2失败后自动换实例的完整恢复，主协议不假定存在。
5. 所有臂接近点共用同一个只读floor/置信/高度快照，原距离1.3–2.5m、期望1.4m、floor置信≥0.15、名义高度0.225m±0.1m、同侧cos≥0、机器人位姿必需、require_safe=true。当前旧快照来自GA地图，报告为“固定既有地面支持条件下”的诊断，不能拿它验收独立导航地图。
6. 26邻接不替换主查询。已有157格/9片结果可作为局部表示历史控制，不能扩为全地图候选基线或按GT挑7个好片。若未来明确评估同一冻结26邻接策略，须四臂同时使用、单独命名，不能混主表。

目标定位采用独立visual表面支持，主误差为候选坐标到最近**正确查询类实例**表面的3D距离；同时给XY footprint距离、错类/unknown标记。既有0.1m局部地图阈值沿用XY≤0.07071m且3D≤0.08660m，不为成功放宽。误差对所有可评价返回目标统计，不只对正确目标；无目标返回无坐标，记失败/N/A，不填0误差。完整实例目标若使用中心定义必须另立坐标语义，不能把模型原点当表面真值。

## 8. 七个指标、SPL和失败分母

每个任务块记录是否存在目标、输入是否有效、候选列表、首选、所有接近点尝试、发布决策、ROS发布序号、planner/action结果、轨迹、碰撞及停稳。离线字段前缀`would_`，与真实`published`分开；本轮真实发布数0不等于零错误发布率。

| 指标 | 主定义 | 必须同时报告 |
|---|---|---|
| 目标检索成功率 RSR | 正例任务中首选目标定位正确的数量 / 全部预定正例任务；无候选、错误/不可确认均不算成功 | 仅输入有效条件下RSR、候选生成召回、无候选率和unknown上下界；未被观测压力例单列。 |
| 错误目标发布率 WPR | 错误类别/错误定位/不存在目标却发布的任务数 / 全部预定任务；离线为`would_publish` | 错误发布数/全部发布数；若无发布则条件比例N/A。T4错误发布率单列；GT不完备时给已知错下界及unknown全错上界，不删掉unknown。 |
| 目标定位误差 | 可评价返回目标到正确类别visual表面最短距离，median/mean/P90，单位m；同时给XY误差 | 返回数量、无坐标数量、GT不可评价数量、错类数量；无目标任务误差N/A，仍统计误发布。 |
| 合法接近点率 LAR | 满足floor证据、距离、高度、同侧、完整足迹/自由体积及已知区域约束的最终接近点数 / 全部正例任务 | 原语义规则通过率单列；对正确检索任务的条件LAR；仅`safe=True`不能算合法。collision代理通过只标proxy，非真实验收。 |
| 路径规划成功率 PSR | 正例中产生通往合法接近集合、无未知穿越且满足足迹约束路径的任务数 / 全部正例任务 | 给定合法接近点的条件PSR；空路径、不可达、超时、服务未就绪分别计数。缓存未规划全部N/A。 |
| 实际导航成功率 NSR | 正例中在预算内到正确实例合法接近集合，未发生禁碰撞/未知侵入，且停稳的数量 / 全部预定正例任务 | 输入有效、已发布、规划成功条件下NSR；Nav2结果与独立GT验收分列。T4另报拒识，不加入正例到达率。 |
| SPL | `mean_i[S_i * L_i / max(P_i,L_i)]`，分母为预注册可达正例任务全集；所有已确定失败S_i=0 | 已确认启动失败/无候选且未运动可记P=0、SPL=0；其它已确定失败也贡献0，不必伪造轨迹长度。成功却缺轨迹或成功状态不明时保留任务并给全分母上下界；参考L未验收则该批正式SPL未完成。不存在/GT不可达/起点已在目标集合分别列出。 |

SPL的`L_i`必须来自**同一与预测无关的GT合法接近集合**（多同类取满足共同任务条件的任一实例），不是每种方法自己选出的goal最短路，也不是直线距离。集合按GT实例支持、floor、已知观测域、足迹/净空及同侧规则固定；GT只供评分。路径参考先在开发环境验证规划分辨率与收敛性，不能把未经验收的保守代理称精确最短路。`P_i`由Gazebo GT基座轨迹的水平弧长积分，包含失败前的绕行/恢复。预注册正例要求L_i>0；已经在接近集合的起点另列，不用0/0约定制造高SPL。采用标准成功加权路径长度定义，参见[导航评价建议](https://arxiv.org/abs/1807.06757)。

闭环预算预案：查询后最多90 sim s，墙钟最多300s；成功后另观察5 sim s。Nav2自然SUCCEEDED与独立GT到合法集合（可通行空间内最短距离≤0.25m）同时满足，停止窗口位移≤0.05m，末端线/角速度≤0.001m/s、rad/s。0.25m仅为到达容差，**不得膨胀安全集合**：实际末端位姿和整段轨迹仍须满足floor、已知区域、完整足迹/净空等约束，末端还须满足目标距离和同侧；任何禁碰撞/未知侵入失败。原历史0.5m GT到goal验收与该新协议不等价，不重标旧成功。当前Bridge默认执行超时300s，后续执行器须落实90 sim s外层任务预算并记录取消，不假称现有默认已满足。

失败流水账至少含：`STARTUP_FAILURE / RESET_INVALID / INPUT_INVALID / QUERY_UNSUPPORTED / NO_CANDIDATE / WRONG_TARGET / GT_UNRESOLVED / NO_LEGAL_APPROACH / PLAN_FAILED / GOAL_REJECTED / CONTROL_ABORTED / TIMEOUT / COLLISION / UNKNOWN_INTRUSION / STOP_UNSTABLE / SUCCESS / CORRECT_ABSTAIN`。记录首个阻断环节和全部后续观测到的事件；同一任务只在主成功率分母出现一次。

未实现整层评价记N/A，不假装方法已尝试后得0；一旦正式运行批次，所有预定尝试进入总分母，启动/运行失败不删。场景/资产缺失在实验前形成BLOCKED清单；运行后缺失或崩溃不按得分补跑/换场景。修复基础设施后如要重测，应保留原批次并对全部方法重建同一配对块。

统计：逐场景/布局先求指标再等权汇总；给E1−E0、E3−E2等配对差值、场景级bootstrap 95%区间（固定重采样seed），二元结果给配对不一致计数。帧/体素/任务seed不作为独立场景n。两项主要融合对照使用预先固定的多重比较校正（如Holm）；前端效应另列预定次要假设。当前n=2旧场景与n=1布局只作描述，不作泛化p值；零错误也必须报告分母及区间，不能称绝对安全。

## 9. Nav2安全阻塞与工程收益

当前代码检查发现：

- [仿真配置](../../config/nav2_sim_params.yaml:271) `allow_unknown: true`；[同文件](../../config/nav2_sim_params.yaml:148) `use_collision_detection: false`。这不能支撑“禁止未知穿越且已通过控制器预测碰撞检查”的主张。
- [语义costmap发布](../../semantic_mapping/runtime/ga_bsvm_node.py:2558)会将目标周围0.2m方形邻域、机器人周围配置0.4m邻域写成0；即使几何障碍层仍在，也不能证明未把未知/障碍变成可走。
- [接近点快照](../../semantic_mapping/runtime/ga_bsvm_node.py:1289)和[纯选点函数](../../semantic_mapping/runtime/query_target.py:153)检查floor、证据、高度、距离、同侧等，**没有完整机身足迹净空/自由体积/路径验证**。原side公式没有确定错误证据。
- [Goal Bridge](../../semantic_mapping/runtime/nav_goal_bridge_node.py:67)负责PoseStamped→NavigateToPose、超时/取消/状态，不独立核验语义目标或完整碰撞安全。存在这个接口不等于闭环已验收。

因此当前闭环为**BLOCKED_SAFETY**，本轮不修这些代码。后续导航前必须形成统一且独立验收的几何地图/未知约束、确认任何清空不会开辟无证据通道、验证真实Go2足迹/自由体积、目标点与整段路径、机器人GT轨迹及全机身禁碰撞统计。正常足端接触地面与禁碰撞要分开；`/foot_contacts`不能替代全机身碰撞日志。不得关闭floor、同侧或净空要求，也不得GT补未知地面。

算法收益只来自固定接口和同输入下的地图/候选质量差值。工程收益包括时间同步、缓存持久化、查询适配、地图接口、几何安全和失败日志；这些可改善可用性，但要在相同算法下另做前后对照。原B1补采路线仍STOP，不把本协议写成继续原位加帧/俯仰搜索的许可。实时性、四足通过性、实机安全、动态物体/开放词汇导航、完整实例分割均无当前证据。

## 10. 每项实验的准备清单、实际入口和输出表

下面“入口存在”不表示可以直接执行全部命令。历史脚本有写回原目录、重推理或重建地图路径，本轮均未调用。

| 实验 | 数据 / 已有程序入口 | 当前缺失条件 | 预期输出（数值不得预填） / 独立场景 |
|---|---|---|---|
| X0 缓存资格核查（本轮完成） | [只读脚本](raw/dog_protocol_preflight_20261108.py)：npz结构/概率、选帧文件存在、共享keys/alpha、profile能力、冻结文件字节比较 | 不检验每个原始视频/全部观测数值，也不验收运行 | [核查JSON](raw/dog_protocol_preflight_20261108.json)；已有2+1场景，新增0 |
| X1 最小离线目标候选（下一轮唯一工作） | Gazebo当前映射`prediction_only_maps.npz`的mean/full/alpha，目标决策`map_evidence.npz`的weight_sum，32源参数、机器人位置和独立visual GT；纯函数`rank_query_clusters/select_approach_goal/plan_query_target` | **尚缺把E0/E1共同缓存接到同一只读查询/评分器的薄适配**；旧目标排序脚本不是融合E0/E1对比。无新模型/融合回放需求；不存在目标和完整净空缺GT/证据 | `tasks.csv / candidates.csv / decisions.csv / metrics.csv / paired_deltas.csv / failures.csv`；只报候选与would_publish，规划/执行/SPL=N/A；1个旧布局、2查询，新增0 |
| X2 当前原前端地图基线 | [历史审计入口](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261105_算法冻结与独立验证审计/config/audit_cached.py)，两套`four_arm_probabilities.npz`；[地图指标](../../semantic_mapping/offline/compare_scannetpp_fusion.py) | 新独立场景缺失；本轮无需重新运行已有评分。原审计入口可能重分组/写文件，不作为X0替代 | `scene_method_metrics.csv / per_class.csv / corrections.csv / costs.csv`，旧2场景描述；正式≥10新测试 |
| X3 七类适配准备与L1 | [训练模块](../../semantic_mapping/offline/segformer_training.py)，setup注册`segformer_dataset/segformer_finetune/segformer_checkpoint`；[RGB点评价](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261107_七类12帧独立RGB点级语义评估/config/evaluate_RGB_points_only.py)可读旧点 | 训练模块默认室外类别、要求electric_bicycle、初始化含硬编码索引；不是即用indoor7训练。缺场景划分、8类监督、室内checkpoint验收、独立2D评测。不得直接套现有命令训练 | `split_manifest.csv / label_contract.json / frontend_scene_metrics.csv / checkpoint_report.json`；训练≥6、验证≥2、新测试≥10，均为计划 |
| X4 E0–E3地图受控2×2 | `compare_scannetpp_fusion.py`和已有四臂缓存工具可复用几何/评分；共同输入另保存F1概率，按第2节固定q_ref | E2/E3未实现本协议适配，缺新测试/监督；需前端后验与共享空间键对齐验收，不改VoxelMap | `factorial_scene_metrics.csv / class_counts.csv / interaction.csv / resource_cost.csv`；≥10新测试场景 |
| X5 外部方法 | F-RBU本地已有；SemanticFusion [run_map.sh](/home/yk/SemanticFusion/benchmark/run_map.sh)、[evaluate_scannetpp.py](/home/yk/SemanticFusion/benchmark/evaluate_scannetpp.py)及历史输入存在；ConvBKI/Kimera见第4节 | ConvBKI/Kimera本地适配/学习/依赖；SemanticFusion严格共同观测预算尚不满足。当前不安装/下载/重跑 | `backend_comparison.csv`与`native_system_comparison.csv`分表，传感器/位姿/表示列必填；正式与相同≥10测试场景匹配，不能单用有利卧室 |
| X6 四类导航闭环 | [主launch](../../launch/semantic_sim.launch.py)、[Nav2入口](../../launch/nav_sim.launch.py)、[Bridge](../../semantic_mapping/runtime/nav_goal_bridge_node.py)；`/text_query→/query_target_pose,/goal_pose→/navigate_to_pose`，状态`/nav_goal_bridge/status` | 第9节全部安全门、统一导航地图、完整实例/无目标登记、碰撞/轨迹/SPL记录器、独立布局。没有合格即用配对执行器 | `episode_manifest.csv / navigation_metrics.csv / stage_failures.csv / trajectories / costmaps`；≥5独立布局，100块/方法，满足安全前不启动 |

各主表统一列至少：`protocol_version, scene/layout, split, task, seed, frontend_seed, method, input_id, pose_source, ontology_version, valid_gt_count, unknown_gt_count, coverage, numerator, denominator, metric, status, reason, runtime_scope`。2D表加GT类型（独立稠密/独立稀疏/3D派生）；3D表加全域/共同域与缺类计数；导航表加target_exists、选中点、would_publish/actual_publish、合法性证据、action结果、L/P/SPL。输出含失败行而非只有成功样本。

## 11. 最小执行版本及唯一下一项

**下一轮唯一应执行：用现有Gazebo厨房缓存完成X1的E0/E1离线类别目标候选配对评价器与一次固定评分。** 不重启原候选研发，不重新融合，不训练或运行闭环。目的首先是让“地图概率→目标位置→保守拒绝”的接口和评价分母可执行，结果可以是两者均失败。

执行契约：

1. 新输出只写 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261108_E0E1缓存目标候选协议验证/`（后续执行时创建，已有则停止并保留）；父批次和生产核心只读。
2. 预先固定两个query任务chair/table、同一末源机器人位置、同一完整3841格地图、同一32源预算与第7节查询规则。读取全部两臂概率，不只复用E1保留的157格。E2/E3标NOT_AVAILABLE，不生成占位伪预测。
3. 先只用预测/元数据生成每臂全部候选、排序与接近点决定，保存后才加载局部visual标签。先验去除、weight_sum共用、坐标与键对应均明确；不以GT重新排序/删候选。
4. 输出全部查询的检索正确/错误/无候选/GT不完整、定位误差、原floor/同侧通过情况和would_publish。缺完整足迹/自由体积时`legal_approach=UNVERIFIED`；局部GT之外为unknown。T1完整单目标、T3遮挡、T4不存在均暂缺合格任务证据，明确N/A；当前厨房chair为多同类局部诊断，table为局部存在目标诊断。
5. 必要检查只包括两臂共享keys/输入与参数、概率/先验读出、无GT进入预测、两条任务均有结果、计数闭合、未知分母未被删、无ROS导入/发布/核心写入。验证E1对相同机器人位置/相同参数的生产纯函数适配一致；不能直接要求与旧robot_position=None排序成绩完全相等。
6. 输出后停止。若全无合法接近点，保留失败；不加源、不换点、不降阈值、不去掉同侧，不以该批决定重新启用已STOP方法。

本轮可复核的唯一命令如下；它只做缓存资格检查，不运行X1，也不启动任何ROS程序。普通终端、现有Python+NumPy+SciPy环境即可，输出路径必须不存在；文件/概率/共享键不一致即停止，不修融合以通过检查。

```bash
cd /home/yk/ws/src/semantic_mapping
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 \
  docs/research/raw/dog_protocol_preflight_20261108.py \
  --output /tmp/dog_protocol_preflight_recheck_20261108.json
```

本轮已经执行X0，结果`PASS_CACHE_PREFLIGHT_ONLY`。全部17份冻结文件一致；两套64帧文件存在；四臂最终概率有效；Gazebo3841格keys/alpha精确一致；运行时可查询类与上述清单一致。只抽查每场景一份观测schema，不宣称128份缓存逐值重验。未运行模型、地图、导航或硬件验收，也未生成新的算法成绩。

最终决策：**E0/E1与F-RBU的同输入地图比较现在有真实基础；E2/E3、ConvBKI室内版与导航闭环仍有明确前置条件。优先检验前端适配和目标定位/保守拒绝的任务价值，不预设GA-BSVM优势。下一轮只做X1。**
