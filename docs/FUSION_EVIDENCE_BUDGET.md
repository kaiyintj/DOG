# 语义体素观测预算

日期：2026-10-07。实现位于 [VoxelMap](../semantic_mapping/runtime/voxel_map.py)，
领域词汇见 [CONTEXT](../CONTEXT.md)。这是当前实现与受控验证说明，尚未完成严格语义真值与独立数据上的正式融合收益比较。

## 规则与目的

同一体素、同一次投影包含 N 个可靠度有限的点。可靠度 r_i 截为 [0,1]；零可靠度也
参与质量均值，避免先删弱点再计算均值而抬高质量。非有限可靠度不参与。

```text
类别分布 p = sum(r_i * p_i) / sum(r_i)
观测质量 q = sum(r_i) / N
有限点支持 b = min(N, max_frame_evidence)
本次预算 e = b * q
有效贡献 e_eff = e * s(观测间隔) * 延迟衰减
alpha += evidence_strength * e_eff * p
```

没有正权重时不创建体素。颜色与特征仍使用可靠度加权均值；`weight_sum`、
`feature_weight_sum`、`color_weight_sum` 使用同一个 e_eff，各自保留既有有限权重上限。
`evidence_strength` 仅缩放类别证据。总 alpha 上限与历史证据衰减保持原有规则。

例如 20 或 200 个同类点，支持上限 3 时，质量 0.2 的预算均为 0.6，质量 1.0 的预算
均为 3。继续增加同质量点不能超过有限支持；这些数值不是识别正确率或独立样本数。
密度仍只由既有可靠度因子计权，本规则没有再次将局部密度乘入预算。

## 2026-11-03：前端像素与空间关联归因

[全量像素来源、四帧核验与9个可视化案例](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261103_前端像素与空间关联归因/README.md)
恢复865/865体素的41440个点的原始像素对应，4帧补算的49152个点概率、实测深度与
三维回投匹配缓存。多数table/shelf与参考的不一致在八类像素概率端已存在；同时
171/865个体素至少有一个正确像素，不能把帧后验凸包上界说成没有正确像素输入。
存在正确点被帧内汇总淹没、局部floor点进入table参考格，以及150类汇聚到other后
改变像素top1的案例。缺少独立2D真值，物体内容物/整体标签粒度不能全归为网络错误。

既有干净软关联输出的全域正确数净增27195，其中新增覆盖正确23050（84.76%），
共同域错→对13529、对→错9384、净纠正4145。这个加法分解适用于正确数/OA，
不适用于mIoU；本轮干净硬/软共同域754190，也不等于此前所有扰动共同域695070。
只完成归因，未实施校准、空间核或其它融合改动，主算法保持原样。

## 2026-11-03：原64帧错误证据追踪

[逐源证据、数学上界及完整对照](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261103_错误证据追踪与单机制改进/README.md)
仅对原38.083%批次缓存做分组算术，未重新推理、重建几何或运行完整地图流程。
6580个纯参考体素中1708个最终错误，865个不能由固定帧后验的任何非负时间重加权纠正；
七个已知类为473/806，shelf为173/235。这个真值依赖凸包上界只用于诊断，不是部署策略，
也不区分网络错误和空间关联造成的输入污染。

等源、匹配先验/浓度的平均相对原方法救回23个、损失44个纯参考体素；589个初错、
后来有正确输入但最终仍错的体素中138个曾经正确后再变错。局部存在历史负担，
但总浓度上限、源拒绝和时间支持压制在这批输入均未触发。按用户指定的A分支，
本次不强行增加冲突遗忘或质量权重候选，主融合算法0行改动。
原方法/匹配平均mIoU为38.083%/37.594%，table为19.141%/16.630%，shelf同为0.771%；
两个上界判断检查通过。三类代表体素全部源/点概率、q、预算、八类贡献和累计证据已留存。

## 2026-11-02：离线的几何/外观正则候选

保留原质量权重、帧内支持、源接纳和浓度上限，对已观测体素的证据比例作一次局部混合：

```text
E_v = alpha_v - prior; S_v = sum(E_v); m_v = E_v / S_v
m'_v = 0.5 * m_v + 0.5 * sum_u(K_vu * m_u)
alpha'_v = prior + S_v * m'_v
```

K 按行归一化；邻域为2.5个体素，使用实测点质心距离、拟合法向、点到切平面距离，以及实测RGB颜色差。
混合保持每个体素的总证据量和覆盖，不把邻居消息再计为独立新源，也不创建未观测体素。
方法借鉴 [SemanticFusion 的几何/外观正则](https://arxiv.org/html/1609.05130v2#S3.SS4)与
[BKI 的空间核思想](https://arxiv.org/html/1909.04631v2)，是固定局部规则适配，未训练或完整复现其模型。

实现：[bounded_view_fusion.py](../semantic_mapping/runtime/bounded_view_fusion.py)，
回放：[refine_scannetpp_fusion.py](../semantic_mapping/offline/refine_scannetpp_fusion.py)，
结果：[单场景最小改进批次](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261102_质量视角几何改进/README.md)。
共同desk映射修正后，完整方法七类mIoU/八类准确率为38.083%/63.132%，上述候选为38.140%/63.314%；
这是单个开发场景的小幅收益，NLL/Brier没有改善，table/shelf有损失。去熵及视角限额候选未取得精度收益。
本轮11项最小检查通过；新核只用于离线比较，在线节点仍使用原有更新。共用profile已补desk→table别名。

### 同日补充：语义亲和的单规则实验

在上述几何/RGB核上乘入冻结的证据比例相似度，再按行归一化：
`K'_vu ∝ K_vu * (sum_c sqrt(m_vc * m_uc))^2`。仍只混合一次、系数0.5，保持每体素证据量。
借鉴 [E²-BKI 的语义一致基元处理](https://arxiv.org/html/2509.11964v2#S4)，这里仅为固定亲和规则，未复现其EDL、聚类或椭球核。
算术平均使用自己的概率向量执行同一规则；没有按真值选边、选类或调参。

[最小批次](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261102_语义边界最小对比/README.md)
复用原64帧缓存：新候选七类mIoU/八类准确率为38.205%/63.373%，上一版为38.140%/63.314%，
同规则平均为37.930%/62.938%。table略恢复、shelf未恢复，NLL/Brier仍差于原融合。
7项相关检查通过；该候选保留为离线研究入口，不替换在线更新。

### 2026-11-03：每源证据的空间软关联

[新最小批次](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261103_空间软关联最小扰动/README.md)
只改变空间分配：将已接纳源帧各硬格的证据，按实测质心对相邻8个格心作三线性分摊；
同帧目标格先合并再限原帧预算3，时间/源接纳和总证据上限200保持。
分摊不依赖已有地图类别，不将分支计为独立视图；目标格限额使总分摊量不增加。
它是固定插值适配，未使用位姿协方差，不是已校准的空间不确定性推断。

实现仅供离线：[soft_voxel_fusion.py](../semantic_mapping/runtime/soft_voxel_fusion.py)，
[对比入口](../semantic_mapping/offline/compare_spatial_association.py)。干净全域七类mIoU/准确率为40.212%/66.408%，
同关联算术平均为41.477%/66.023%。在0/2/5cm平移和3次非零噪声注入下，相对退化区间跨零，
未证明超出原关联或匹配平均的抗扰收益；table/shelf、概率评分、增加覆盖与内存的代价见批次。
3项最小检查与原干净基线复算通过；未切换在线节点。

### 同日补充：预算因子、重复源与顺序

[最小补测](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261103_证据预算与有限确认最小对比/README.md)
固定原硬关联与帧内分布，对跨帧预算分别使用完整`min(N,3)*q`、等源、仅质量、仅有限点支持和无帧内点数限额，
最终读取统一匹配完整方法先验/总浓度。七类mIoU依次为38.083%、37.594%、37.791%、37.795%、37.034%。
原始最大总浓度49.277，取消200上限完全相同，本数据未验证该上限的性能作用。
每第4源复制至10次共208次调用时，有源身份的输出完全不变；关闭源身份后mIoU为36.909%。
每4帧局部反序保持类别不变，最大概率差5.79e-8。均为单场景组件证据，未测试真实时间错配或增加在线机制。

## 历史老化与观测支持分开

启用时间衰减时，历史证据依据点云采集时间连续指数衰减；剪枝时间已经晚于迟到观测时，只把新贡献
衰减到相同地图时间，避免历史二次衰减。源图像时间只用于同源识别与短间隔支持。
处理到达时间不替代任何传感器时间。普通剪枝遇到略落后的 `/clock` 时保留已有衰减
时间下限，不能重锚后让下一帧重复老化。

CARLA 六张消融地图记录已处理 LiDAR 的共同终点，包含没有匹配 RGB 的帧；报告前
一次性把未再次可见的体素老化到该终点。此步骤不删除体素、不增加观测或 GT 支持，
报告中的 `voxel_evaluation_time_sec` 保存各 offset 的终点。

支持间隔 h 最多为 `evidence_decay_reference_sec`（默认 0.1 s）。参考保留率 d 为
`evidence_decay`，0 < d < 1 时使用：

```text
h = min(观测间隔, reference_sec)
s(h) = (1 - d ** (h / reference_sec)) / (1 - d)
```

h=0 不注入，h 达到参考周期后 s=1。d=1 时 s=h/reference_sec，d=0 时每次正间隔
只保留当前观测。首次源观测按一份预算接纳。相同体素的 1、10、100 秒空窗都只允许
重现时本次一份预算；启用衰减时，空窗期间的历史按完整时间衰减。

2026-10-06 按当前静态室内实验假设，`semantic_mapping_sim_indoor.yaml` 使用
`evidence_decay: 1.0`、`voxel_ttl_sec: 0.0`：视线转移或遮挡不降低历史支持，也不因
300 秒未重见删除体素。没有新观测仍不会增加证据；同源去重、每次质量预算、总 alpha
上限 200、30 m 半径和 250000 个体素的容量限制保持。新源观测仍可改变类别，不把旧
判断冻结。其它三个 preset、通用 VoxelMap 默认值和 CARLA 对照保持原时间衰减。

现有 `last_observed_at_sec` 保留观测时间；静态室内不因年龄单独强制复查。传感器/TF
有效性与速度控制输入过期检查仍独立执行；保存历史地图不能替代当前导航输入。
当场景包含被搬动的家具或行人时，不能直接沿用这个静态假设。

新增 [静态室内回归](../test/test_indoor_static_memory.py) 经实际 `VoxelMap.update/prune`
与 `GABsvmNode.select_class_query_target` 验证 5/60/600 秒空窗、不重复贡献、不补账及
饱和旧错误可纠正。配对固定数组的快/中/慢/不衰减四档各有 8 个用例，失去查询资格
分别为 7/5/3/0；关闭衰减但保留旧 TTL 的 8 个用例仍有 2 个被时间删除。
这些是查询门限下的受控数值性质，不是真实图像遗忘率、遮挡识别率或论文成功率。
尤其“不衰减 0/8”由初始已满足查询条件、随后没有矛盾输入且关闭时间遗忘的构造决定，
只验收配置按设计工作，不能用于证明不衰减优于慢衰减或其它记忆方法。固定输入的
100 份可靠新源纠错同样不证明真实纠错能力。当前静态配置是待比较的实验选择；它可能
保留暂时的投影或分类错误。物体被搬动、变化检测与几何空闲更新未覆盖。
原配置快照、48 个完整记录与复现脚本保存在本机
`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261006_static_memory/`。
156 项相关检查通过、主包重新构建通过；当前配置另完成一次真实 Gazebo 查询、Nav2
自然成功和 5 sim s 停止观察。该次目标到最近同类模型原点 XY 误差 .727 m、GT 到
goal .224 m；沿用原验收门限，没有据此声称目标精度提升或正式成功率。该流程预热、
低头、恢复后立即查询，没有专门构造长不可见空窗，所以不是本次时间遗忘改动的验证。

10 月 7 日补充真实移动、转离 45 sim s 与回看输入，三次固定程序通过动作、自然导航
和停止验收；真实目标原点误差仍为 .438—.668 m。按实际投影输入、源身份和剪枝事件
的配对回放，原衰减在三个停留终点都无候选，60 s 半衰期和不衰减都保留候选/接近点。
回看后慢衰减的可接近目标原点距离均略低于不衰减；不衰减未定为最佳。实际执行导航
仅对应不衰减，回放不证明其它策略导航成功、同实例重确认或真实纠错。完整原始输入、
相机/轨迹图和定义见本机 `20261007_motion_revisit/README.md`，位于同一结果根目录。

**契约变化**：仅在持续可见、源时间递增、相邻间隔不超过参考周期、未触发预算截断且
点云老化间隔与源图支持间隔一致、观测分布与质量恒定时，保持原有连续时间采样等价。
原 0.05/0.1 s 回归仍保留；
较慢采样不会补计未观察的时间，因此不再承诺任意帧率、遮挡或乱序序列严格等价。
“短于参考周期”是支持归一化假设，不是几何可见性或视角独立性的证明。

## 源图像贡献归属

`VoxelMap.update(..., source_id=(camera_id, image_stamp_ns))` 接收相机身份与整数源图
纳秒时间。ROS adapter 从已经检查同帧的 RGB Header 提取它，随投影数据与历史 TF
重试队列保存；三条 CLIP、完整 posterior、hard-mask 路线都传递相同信息。
CARLA adapter 从实际选中的历史 RGB 记录提取源时间；六种体素消融共享源身份。

每个体素、每个相机保存最多 `source_history_size` 个源时间（默认 32）和单调淘汰水位：

- 已保存的源时间：拒绝重复贡献，也不刷新 TTL、颜色、特征或观测计数。
- 窗口内未见过的旧源：允许贡献，按距最近已保存源时间的间隔做短周期归一化。
  点云时间递增而源图像乱序，是近似同步可达的情况；这不会重置历史衰减时钟。
- 更早于或等于已淘汰水位的源：保守拒绝，避免缓存淘汰后重复源重新累计。
- 同源图像首次覆盖的新体素：没有该体素的历史贡献，仍可接纳。
- 剪枝删除体素时，源状态一起释放；重新创建的体素没有已删除的历史证据。

内存按体素数、固定相机数量及源历史上限有界；运行中的 ROS 与 CARLA 各使用一个固定
相机身份。32 是近期源记录数量，不是秒数，超出窗口的唯一旧源也可能被保守拒绝。
调整传感器频率、同步或重试窗口时，应重新确认该上限，不宣称无限历史精确去重。

无源身份但有时间戳的直接数学调用，仍按点云间隔作有界支持归一化；没有时间戳的
既有调用保留每次一步衰减。这些调用不能提供源图像去重保证，两个实际 adapters 已补齐身份。

ROS adapter 监听时钟自身的负向回跳通知，在回跳发生时调用 `reset_clock`，统一重锚
观测与衰减时钟、清除旧源历史、同步器输入队列、IMU 缓存、待重试帧和旧动态 TF，
保留地图证据与静态 TF。清空同步器可避免新 epoch 的较小时间戳被旧满队列不断淘汰。
当前 ROS 时间暂时落后点云时间不能触发重置。源身份调用的迟到观测仍衰减到已有地图
时间；时钟重启必须显式调用 `reset_clock`。无源身份的既有数学调用保留自动回退契约。
历史 TF 不可用的帧仍等待有界重试，不使用最新 TF 代替历史 TF。

点云顺序与语义输出时间分别维护：`latest_observation_ns` 拒绝较旧点云，即使上一帧
全部被去重拒绝也保留此保护；`latest_fused_observation_ns` 只随实际正贡献推进。
`update` 的新建/更新数量只统计收到正贡献的体素，地图 revision 仍记录老化与源状态
变化。全帧没有贡献时不发布新时间的语义/不确定性点云，也不触发查询重试；同源图像
首次覆盖新体素时仍能融合并推进输出时间。回跳会清空两个时间状态，等待新观测后再发布。
语义点云与不确定性点云的发布步长按成功融合帧计数，TF 丢帧、迟到帧和重复源不占用
发布名额，避免持续融合期间因抽样编号恰好落在丢帧上而长期不发布。

## 验证性质与当前边界

测试通过实际 `VoxelMap.update`、三个真实感知回调、投影/TF 重试以及 CARLA 离线
评测入口，验证饱和质量、近零质量、同源复制、新覆盖、不同相机、乱序新源、有限历史、
空窗重现、辅助权重、稳定历史后的可靠纠错和孤立噪声。历史延迟/剪枝组合及无时间戳
调用的回归保留。仿真时钟重启同时覆盖 ROS adapter 与地图。

受控示例分别使用总 alpha 上限 20/200、每次支持 3：100 份稳定旧类别之后，复制低质量
单次噪声不会翻转；随后 10/100 份可靠新源均能纠正，且新类别证据比例超过 0.7。
室内配置仍为总 alpha 上限 200；这些固定数组验证持续更新性质，真实图像的纠错所需
观测量应由匹配实验测定，不照搬测试中的次数。

尚未实现相机视角相似度折扣、有效独立样本量估计或几何遮挡判断。不同源图像不自动
等于独立的新信息。需要固定输入、独立真值与平均/加权平均/旧限幅等基线比较，才能
说明融合收益、查询或导航收益；证据更多、熵更低和测试通过都不能证明这些收益或原创性。

首次融合改进验收时共 451 项测试通过（446 项在沙箱内，5 项节点/进程夹具使用本机权限），没有最终
跳过。本地 ADE20K snapshot 已显式启用并完成真实推理、完整 posterior 与 ROS 传输
检查；这不等于场景识别质量验收。主包构建、安装配置对照、文档本地链接和 diff 检查通过。

随后复核确认并修正两个 ROS 时间问题：时钟消息落后误触发重置、全帧去重后刷新输出
观测时间。本次新增 5 项回归，149 项相关数学、回调、CARLA、主动感知与代码规范检查
通过，另 1 项真实 ROS 节点构造/回跳/销毁检查使用本机通信权限通过。测试使用本机
ROSClock、TimeSource、历史 TF 缓存与实际不确定性接收回调，覆盖假回退、真实回跳、
迟到源观测、零有效贡献、旧动态 TF 清理、静态 TF 保留和同源新覆盖；未整套重跑测试，
也未运行 Gazebo 或硬件实验。修正后的主包定向构建、29 个本地文档链接与 diff 检查通过。

同一受控 K=8、20 点、固定类别分布例子，`sum(alpha)-8` 为不含先验的证据总量：

| 数值性质 | 修改前 ecbb89d | 修改后 |
| --- | --- | --- |
| 首次贡献，质量 0.2 / 1.0 | 3 / 3 | 0.6 / 3 |
| 10 秒空窗重现的支持倍率 | 78.8459 | 1 |
| 重现后的总证据，质量 0.2 / 1.0 | 192 / 192 | 0.963463 / 4.817310 |

以上来自通用默认衰减 0.995 的纯数组调用，不是当前静态室内 preset 的数值，也不是
录包中错误发生率或方法精度提升。

10 月 3 日扩大审查后又修正了满同步队列回跳阻断、普通剪枝回退衰减时间、CARLA
全图统计时刻不一致，以及导航桥随暂停时钟停止超时检查四项问题。回归使用实际
ROS 时钟、原生同步器和真实节点定时器；CARLA 受控数据覆盖缺 RGB 的尾帧。
此次完整检查 467 项首轮通过，1 项格式修正后单独复验通过，包括本地 ADE20K 推理/ROS
传输。实际仿真又暴露发布编号被丢帧消耗的问题，已修正并新增一项回归；受影响的
76 项融合/后验/格式检查通过。累计 469 项检查最终通过；主包重新构建通过。
运行结果见 [当前状态](PROJECT_STATUS.md)。

后续静态场景新增 `last_effective_observed_at_sec`：只由正有效注入的新源刷新，
不要求限幅后的总浓度净增长；拒绝/零贡献/剪枝不刷新，时钟重启令时间未知。
候选以有限证据权重汇总 80% 支持年龄、新鲜支持及已知时间比例。它们作为决策层
的复查输入，保持当前融合质量、点预算、源去重与空窗不补账规则。
发布前预算确认及本轮实验口径见 [STATIC_CONFIRMATION.md](STATIC_CONFIRMATION.md)。

## 三组离线机制预实验

`semantic_mapping.offline.fusion_mechanism_probe` 使用已有 `fusion_trace`，
默认均匀选取 12 帧；`--frames 0` 使用全部观测。它不启动 ROS、Gazebo、模型或导航，
从源码目录运行即可，不需要重新构建。先使用默认规模检查流程，再决定是否扩大。

在本机一个 Bash 终端执行；前提是 `python3` 可导入 NumPy 和 Matplotlib，
原始 `run_04/fusion_trace` 仍存在。输出自动放入独立批次；已有非空目录会拒绝覆盖。

```bash
(
set -e
cd /home/yk/ws/src/semantic_mapping
fusion_output=$(mktemp -d \
  "/home/yk/ws/indoor_benchmark_runs/aws_small_house/$(date +%Y%m%d_%H%M%S)_fusion_mechanisms_XXXXXX")
PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/semantic_mapping_matplotlib \
python3 -m semantic_mapping.offline.fusion_mechanism_probe \
  /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261007_motion_revisit/run_04 \
  --output "$fusion_output" --frames 12 --seed 20261012
printf '\n结果目录：%s\n' "$fusion_output"
)
```

中止使用 `Ctrl+C`。正常结束打印 `passed: true` 及四项机制检查；任一检查失败返回
非零状态，先检查结果和输入变换，不把失败当成论文结论。中断目录可能只有部分文件；
以成功退出和完整 `summary.json` 为完成依据，不向原目录重复写入。

三组都是重置地图后的局部受控探测，不是整段轨迹回放：

- 质量：逐体素按固定种子嵌套抽样 25%/50%/100%，向上取整且至少留一点，
  记录实际点数与质量；当前实际首次注入与旧 `min(sum(r), max_frame_evidence)`
  预算公式比较。旧公式对照不等于旧版本完整算法。
- 重复：同一源重复 1/3/10 次，投影间隔为两个参考周期。输入保留源身份，
  对照只在地图调用处省略身份，以点云时间接纳每次投影；间隔均超过参考周期，
  排除短间隔归一化差异。另检查同源首次覆盖新体素仍可更新。
- 空窗：使用相邻真实不同源图像，第二帧源图、点云、处理时刻共同平移，
  形成 5/30/60 秒源图间隔；只比较共同覆盖体素。对照只恢复旧无界间隔公式，
  其余调用使用实际 `VoxelMap`。间隔中执行无删除剪枝，不回放轨迹相关空间剪枝。

统一关闭历史衰减、TTL 和空间删除，其余融合参数取录制值。有效贡献从
`last_effective_updates` 读取，位于总 alpha 限幅之前、尚未乘 `evidence_strength`。
输出 `quality.csv.gz`、`duplicates.csv.gz`、`gaps.csv.gz`、`summary.json`、
`mechanism_curves.png` 和批次 `README.md`，原始输入只读。

这些结果只验证质量、重复与间隔约束；不包含独立语义真值、真实纠错、导航或准确率。
均匀抽样帧和逐体素记录都不是独立采集次数。正式收益仍需独立数据、真值和整段融合
对照；不可用本预实验的 `passed` 或曲线代替正式效果评价。

## 局部几何参考与真实纠错样本检查

新增两个源码离线入口：

- [prepare_fusion_reference.py](../semantic_mapping/offline/prepare_fusion_reference.py)：
  固定厨房世界坐标 ROI `[5.4,-0.4,-0.15]` 到 `[7.8,3.4,1.6]`，用场景 SDF 的视觉和
  碰撞表面标注记录端点。保留邻近未映射物体作为竞争表面；不读取 logits 或可靠度。
  两种表面须同类、距离不超过 0.05 m、与其它类别至少分离 0.02 m；一个体素中的
  所有唯一端点须同类且已解析。未解析和混合体素保留并排除，不用包围盒填充标签。
- [scan_fusion_corrections.py](../semantic_mapping/offline/scan_fusion_corrections.py)：
  连续回放原始观测与剪枝事件，通过实际 VoxelMap 检查当前融合，另用普通点概率平均
  与可靠度加权点概率平均识别共同初始错误集合。两种平均保留全部历史，仅用于样本
  检查；不构成正式旧证据规则对照。几何标签只进入评价，不改变预测输入。

本机一个 Bash 终端执行；需 NumPy、SciPy、Matplotlib、Small House 资产及原始输入。
不需要模型推理、ROS 启动或构建。需要中止时按 `Ctrl+C`；结果放入独立批次，原始输入只读。

```bash
(
set -e
cd /home/yk/ws/src/semantic_mapping
export PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/semantic_mapping_matplotlib
fusion_reference_output=$(mktemp -d \
  "/home/yk/ws/indoor_benchmark_runs/aws_small_house/$(date +%Y%m%d_%H%M%S)_local_reference_XXXXXX")
python3 -m semantic_mapping.offline.prepare_fusion_reference \
  /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261007_motion_revisit/run_04 \
  --output "$fusion_reference_output"
python3 -m semantic_mapping.offline.scan_fusion_corrections \
  /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261007_motion_revisit/run_04 \
  --reference "$fusion_reference_output" --output "$fusion_reference_output"
printf '\n结果目录：%s\n' "$fusion_reference_output"
)
```

正常完成产生 `reference_labels.npz`、`reference_metadata.json`、`reference_preview.png`、
`sequence_spec.json`、`correction_scan.json`、`correction_candidates.csv`、
`navigation_extension_candidates.csv`、`correction_history.csv.gz`、
`correction_sample_preview.png` 与批次 `README.md`。阴性样本检查也是有效结果；
`formal_correction_experiment_ready: false` 不是程序失败。中断目录不作为完成证据；
再次执行使用新目录，不覆盖已有结果。

样本初始状态取回看动作开始前，即记录的 `turn_back`，本条为 100.06 s；主窗口到
`complete` 117.27 s，包含真实转向及随后停留。112.265–117.27 s 的停留段另取自身
初始错误集合，避免把此前已经纠正的体素误算为停留段纠错。导航延长段单独报告。
初始未覆盖、没有再观测、观察不足及仍错误的体素分别保留。

初步候选要求共同初始错误、至少六个不同源的正有效更新、至少一次输入 argmax 与
参考类别一致；另报告连续六次输入 argmax 正确的候选。稳定纠正定义为首次正确后，
再有五次不同源的有效更新仍正确，总共六次；重复源不增加计数。不同源不等于独立
视角，正确输入 argmax 也不自动证明图像清晰。

2026-10-12 本机实际运行：176 帧连续回放；局部 1589 个观测体素中 816 个符合候选
规则（floor 414、wall 206、chair 72、table 124），773 个排除。三方法主窗口共同初始
错误 127 个；20 个桌子体素满足初步候选条件，但持续正确输入与稳定纠正均为 0。
单独停留段无足量候选；导航延长段有 32 个共同初步候选、1 个持续正确输入候选。
批次位于 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261012_153638_local_reference_hE2mT1/`。

这是独立于预测的局部几何参考候选，参考域只是记录端点并集。位姿误差、表面近邻
匹配及视觉/碰撞差异仍可能影响标签；不声称严格逐点真值、全场景覆盖或正式 mIoU。
本条又是此前保留的成功采集，不能代替独立测试集。下一步需独立核验参考标签，并补
同一区域不利视角到持续正确新观测的记录；当前结果不证明融合纠错失败或方法收益。

## 固定记录的质量预算对照与纠错证据诊断

[fusion_correction_ablation.py](../semantic_mapping/offline/fusion_correction_ablation.py)
在同一条记录上连续运行当前融合与仅恢复 `min(sum(r), max_frame_evidence)` 的旧质量
预算。源去重、间隔上限、总证据上限、衰减配置和记录剪枝均相同；不等于旧版本完整
算法。运行代码仅将既有质量公式抽为 `_frame_evidence`，默认数值与行为不变；旧公式
只在离线子类中覆盖。原始输入与既有参考只读。

本机一个 Bash 终端运行，需现有 Python 项目依赖、NumPy 和 Matplotlib；不启动
ROS/Gazebo，不需要构建。中止按 `Ctrl+C`，非空输出目录会拒绝覆盖。此前局部参考
目录已被重命名，下面使用核对过的实际路径：

```bash
(
set -e
cd /home/yk/ws/src/semantic_mapping
export PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/semantic_mapping_matplotlib
fusion_reference='/home/yk/ws/indoor_benchmark_runs/aws_small_house/有多少可评估区域、纠错输入是否充足、地图后验如何变化”。目前还不能证明新融合方法提高了准确率或纠错速度。'
fusion_ablation_output=$(mktemp -d \
  "/home/yk/ws/indoor_benchmark_runs/aws_small_house/$(TZ=Asia/Taipei date +%Y%m%d_%H%M%S)_quality_correction_XXXXXX")
python3 -m semantic_mapping.offline.fusion_correction_ablation \
  /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261007_motion_revisit/run_04 \
  --reference "$fusion_reference" --output "$fusion_ablation_output" --voxel 22 2 1
printf '\n结果目录：%s\n' "$fusion_ablation_output"
)
```

2026-10-12 实际回放 176 个观测和 65 次剪枝，两组正更新接纳位置一致，输入类别分布
完全相同。整段限幅前注入量为当前 104823.48、旧预算 120889.91，减少 13.29%。
终点 816 个参考候选全部被覆盖，当前与参考一致 601、旧预算 599，分别 73.65% 和
73.41%（差 0.25 个百分点）。差异来自椅子 32/72 对 30/72；桌子均为 0/124。
这些是局部几何候选一致率，不是严格语义准确率，不能把地板/墙的高占比掩盖物体表现。

两组共同初始错误 128 个；这与上节三方法检查的 127 个是不同对照集合。主窗口20个
共同初步候选，均无终点稳定纠正。含导航的延长段33个共同候选，当前终点稳定3个、
旧预算1个；旧预算曾稳定2个，其中1个之后反复。稳定要求末尾连续六次不同源有效
更新后的地图类别均正确；若曾稳定后又错，最后只短暂恢复正确不算重新稳定。
失败、输入不足、未重观测和反复都保存在逐体素结果中。

诊断体素 `(22,2,1)` 每次最多3个点，因此两种预算公式在这里相同。历史证据19.2765，
后续9次实际更新新增4.0213；初始 unknown 相对 chair 的优势4.9882，后续仅抵消0.7566。
两组均未触发该体素的回看后总量限幅，未纠正不能归因于新质量限幅。chair 后验从回看
起点的11.47%增至14.89%，最终仍为 unknown。以全部9次更新（含错误输入）的平均
证据向量作固定数值续推，两组都再需70次等效更新首次超过所有其它类别、75次达到
连续六次正确。这是“后续均值不变且为真正新源”的条件估计，不是新增真实样本、未来
秒数或真实纠错成功率；wall 也是需超过的竞争类别，不能只计算初始 unknown 差额。

产物为 `ablation_summary.json`、`reference_snapshots.csv`、`frame_budgets.csv.gz`、
`recovery_candidates.csv`、`diagnostic_history.csv`、独立标注的假设续推 CSV/图和批次
README。本机批次：
`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261012_215406_quality_correction_6ggzfqaw/`。
单条历史记录及未经独立核验的局部标签限制仍在，不把相关体素计为独立重复实验。

## 六组方法的论文可行性预实验

[fusion_feasibility_benchmark.py](../semantic_mapping/offline/fusion_feasibility_benchmark.py)
按固定[实验配置](../config/benchmark/fusion_feasibility.json)执行六组方法：完整融合、旧
质量预算、无源身份、无界间隔、不同源帧等权平均及质量加权平均。两种平均共用帧内
可靠度加权后验和源去重，按定义保留未限幅的观测历史并剔除先验；不是此前按点平均
的样本扫描基线。四组融合共享实际总证据上限、源数据和剪枝。无源身份消融明确改为
按点云时刻计支持间隔；不把它称为只关闭一条重复判断。

本机单个 Bash 终端运行；需现有 Python 项目依赖、NumPy/SciPy/Matplotlib，以及
原始 `run_04/fusion_trace` 和既有局部参考。不启动 ROS/Gazebo，不需要构建。`Ctrl+C`
中止；输出用新空目录，已有非空目录拒绝覆盖。正常完成包含完整 summary、README和
图表；`strict_semantic_gt: false` 表示参考性质，不是程序执行失败。

```bash
(
set -e
cd /home/yk/ws/src/semantic_mapping
export PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/semantic_mapping_matplotlib
fusion_reference='/home/yk/ws/indoor_benchmark_runs/aws_small_house/有多少可评估区域、纠错输入是否充足、地图后验如何变化”。目前还不能证明新融合方法提高了准确率或纠错速度。'
fusion_feasibility_output=$(mktemp -d \
  "/home/yk/ws/indoor_benchmark_runs/aws_small_house/$(TZ=Asia/Taipei date +%Y%m%d_%H%M%S)_paper_feasibility_XXXXXX")
python3 -m semantic_mapping.offline.fusion_feasibility_benchmark \
  /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261007_motion_revisit/run_04 \
  --reference "$fusion_reference" --output "$fusion_feasibility_output" \
  --spec config/benchmark/fusion_feasibility.json
printf '\n结果目录：%s\n' "$fusion_feasibility_output"
)
```

2026-10-13 实际完成176帧、65次剪枝完整回放。固定816个局部几何参考候选下，六组
终点一致数分别601/599/601/597/595/600；完整方案的参考NLL 1.3849，高于源帧平均
1.1347及质量帧平均1.1970。完整方案的分类一致数略高，但置信度指标未领先。源帧
平均也正确处理重复来源，不能把去重消融的巨大差异当作对这些强基线的巨大优势。

质量排序AUROC：floor .8917、wall .7893、chair .5015、table .0974。都是相关的逐帧
体素观测与几何候选标签；椅子排序接近随机，桌子排序反向，需要独立核验标签、
投影和模型输入。表面平均距离不超过.01/.02/.03米的候选子集单独报告，只是距离筛选
敏感性分析，不能代替新真值标注；完整方案在三个子集的桌子一致数仍为0。

固定种子按类别/方向抽样，选取连续三个不同源输入同向、随后出现相反输入的片段；
选择依赖输入与参考关系，不依赖方法结果。实际131个片段：64个正确→错误，67个
错误→正确。每片段10档压力与6方法形成7860条记录，并非7860次独立采集。抗污染
集合为floor25、wall32、chair7，没有table候选；恢复集合为floor7、wall18、chair16、
table26。真实后续源最多24个，保留错误输入、未纠正与观察不足。

同源错误输入重复10次后，完整方案改错1/64（1.56%），无源身份改错25/64（39.06%）；
60秒空窗后一次错误输入，完整方案改错1/64，无界間隔改错40/64（62.50%）。正确→
错误方向44/64个片段缺少六个不同源跟进，不把它们用于声称稳定恢复成功率。相反，
60秒空窗后一次正确输入，完整方案即时恢复5/67、无界间隔63/67；后续末尾稳定正确
11/67对19/67，但无界组曾正确后反复12个，完整方案2个；21/67个片段跟进不足。
这是抗污染与快速恢复的取舍，不能只展示抗污染曲线。

点集嵌套抽样25%/50%/100%时记录实际点数、质量和抽样后输入方向；25%档64个抗
污染片段中2个抽样后不再是错误输入，67个恢复片段中7个抽样后不再正确。各方法在
同一档接收相同数组，保留方向变化，避免把密度变化自动当成相同错误强度。时刻是
受控重排，源相等关系和顺序保留，原始来源存于 `case_provenance.json`；复制不会
被算作新的独立图像，恢复数据也没有用复制或数值续推补足。

完整产物、阴性结果与结论位于
`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261013_164952_paper_feasibility_9r0miujl/`。
20项相关测试、11项实际结果检查通过；重复/空窗预算不变误差为0，七类/方向实录
片段复算与保存结果一致。默认运行规则未修改，本轮未采集新仿真、运行导航、构建
或硬件。可作为机制与可行性预实验；正式总体收益需独立真值与独立采集，不作显著性
或跨场景结论。

## Standards

复核范围为 ecbb89d 到当前工作树（含新文件），依据根目录与主仓库 AGENTS、领域文档
及 code-review smell baseline。修正后 0 项遗留发现：规则保留在现有融合 module，两个真实
adapters 只传已有源元数据；无图像哈希、通用融合框架、旧路径转发或安全门禁改动。

## Spec

需求依据为本轮“结合交接与当前代码改进”和引用聊天的四项性质。两个 ROS 时间问题
已按后续审核修正；10 月 3 日扩大审查发现的四项问题也已处理。质量、同源贡献、空窗支持和持续
更新都有可观察测试；源状态有界且随体素剪枝释放，重复帧不刷新下游观测有效期。
相近视角相关性与真实场景收益仍未验证，保留为研究与实验任务。

## 运行与交付

参数随四份现有配置提供，没有更改模型、类别、查询门限、Nav2 状态机或 Lite3 运动
门禁。10 月 3 日实际仿真发现 TF 丢帧时三帧抽样仍可使输出过期，室内
`segformer_cloud_publish_every_n_processed` 改为 1；后续用例还固定了机器人同侧
与实际接近距离下限 1.8 m，期望距离 2.0 m、搜索半径 2.5 m；仅增大距离未取得到达。
进一步修正了 floor 家具点误选问题，室内平地接近点按机器人高度估计近地面带，并新增
低头建图后恢复水平的独立用例。融合数学规则不变，运行证据见
[本机复验批次](results/indoor_gazebo_20261003/README.md)。
最终室内站位为期望 1.4 m、实际下限 1.3 m；减速下限 .65 保持 Go2 可执行步态。
当前 chair 功能链通过：目标 XY 误差 .068 m，自然 SUCCEEDED，GT 距 goal .254 m，
5 sim s 停稳通过。没有据此证明融合收益、任意视角分类质量或正式导航成功率。
定向构建与 Gazebo 启动命令见 [RUNBOOK](RUNBOOK.md#1-通用准备)。

```bash
cd /home/yk/ws/src/semantic_mapping
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
python3 -m pytest -q -p no:cacheprovider \
  test/test_voxel_map_algorithm.py test/test_semantic_posterior.py \
  test/test_query_selection.py test/test_reliability_voxel_ablation.py \
  test/test_carla_evaluate_reliability.py
git diff --check
```

## 质量预算评测入口与传感器基础修复（2026-10-15）

当前可复用入口为 `semantic_mapping.offline.validate_quality_budget`，接受 `--run`、
`--output`、`--phases`、`--roi`，读取原 bag/trace 并调用同一运行 `VoxelMap`。
输出目录必须新建或为空；本轮自行写入 running/failed/completed 状态与一致性检查，
失败或中断不能沿用旧成功结果。独立报表入口 `semantic_mapping.offline.report_quality_budget`
只接受完成且检查通过的结果。报表不改参考/summary，也不自动记录人工视觉核验。
所有数字来自当前统计；空参考/零覆盖返回未定义损失；恢复统计区分曾稳定与最终稳定，
保留全部初始错误、输入不足与未恢复的分母。

旧第二批的实际复验保留 186 帧、175 个局部参考体素，标签 NPZ、六方法最终指标及
受控压力汇总与旧版一致。完整方法全部初始错误为 133 个，条件可评估 25 个、最终
稳定 10 个；不能将 10/25 解释为全部错误体素的恢复率。检查通过表示计算一致性，
不证明方法收益或全部局部标签已独立核验。

同日修复 Gazebo Livox 多射线初始化：调用基类正确设置最小/最大量程，初始化期间
跳过规则网格，再保留 CSV 动态射线。修复前静止平面返回短约 0.10 m；修复后实际
1/2/4 m 平面和 RGB 投影通过，包含精确量程边界的 10 组用例均通过。投影使用非对称
视觉靶，并明确拒绝 180° 错误旋转。插件构建安装、C++ 回归 1 项、Python 相关测试
41 项及两个仓库的 diff 检查通过。未重新执行 Small House 算法采集或导航。

新记录的参考量程补偿默认 `0`。只有带旧传感器误差的历史记录，才显式使用
`--reference-range-compensation-m 0.1`；补偿仅用于评价标签，永不改预测输入。
历史批次快捷脚本已转到新实现，要求显式选择新输出，原源码单独保留用于审查溯源。
详细命令、原始验收数据、修复前后投影图及旧包复验见
[本次批次报告](</home/yk/ws/indoor_benchmark_runs/aws_small_house/雷达约 10 cm 的偏差已消除/README.md>)。
