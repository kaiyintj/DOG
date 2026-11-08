# Indoor-7 Gazebo benchmark

核对日期：2026-11-05（B1全源离线诊断选择③：停止扩大B1；固定同侧33格仍0，分层/联合地图/导航UNKNOWN）

本文保存室内方案、静态数据归属和可公开的当前结论。完整启动与操作命令见
[RUNBOOK.md](RUNBOOK.md)。当前只验收 Gazebo，不涉及真实机器人运动。

## 最近证据与适用版本

11月5日最新完成[B1全有效源与几何—语义分层诊断](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261105_B1全有效源与几何语义分层诊断/README.md)：
25源中暖机15、稳定10、无效0。按原3源、原1s规则5源、全稳定10源、含暖机25源回放，固定区正确floor14/23/45/104点、事件11/18/36/88、Coverage1.9477/2.1527/2.5628/2.5628%；固定33格命中/覆盖全部0。
全图floor前置0/9/59/305，但P1前置0/0/0/6且同侧全0；原权重、后验熵与Dirichlet总量置信公式无实现错误，证据增长没有补可见性缺口。
同一10云、无GT/P1/world参与预测的几何分支产生1,469假设，评分P1环168、同侧11、GT静态清楚5，但同侧足迹地面平均84.63%未知、完整观测足迹0，未验收路径。GT只评分不能补未知或选择正式目标。
**唯一选择③：停止扩大B1实验，不支持新采集或直接切换正式分层地图。** 分层有工程动机，但可靠性收益UNKNOWN。无仿真/推理/核心参数/运动/安全修改，新旧地图未拼接。

11月5日最新完成[一次B1定向观测验证](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261105_B1一次定向观测验证/README.md)：
采前284格全属原近侧、33格属B1同侧；一次21.01sim s/57.99wall s直接初始化采集，记录25源、固定选3，3源精确RGB/后验/云对应，间隔1.167/1.000s，无重采/额外视角/目标/速度/导航。
理论284格有15格实际LiDAR命中、14个正确floor共同点、11事件/10体素；独立图3,215格，固定区floor Coverage38/1,951=1.9477%，B1同侧33格仍无输入。
全图670floor中8格权重达2，但置信达0.15为0，可用floor0；独立表面确认38个错误赋floor点，5个纯非地面支持floor格均未过原门。只按用户观测链路门判PASS；严格5cm位姿复现NOT_ACCEPTED（实际偏移5.91cm），无阈值放宽。
原3,841图不变、新图未拼接；GT刚体关联只做评价，联合地图/P1恢复/Nav2/动态安全UNKNOWN。下一方向仅同一连续FAST-LIO会话的地图累计验收，不直接导航，不将新增帧收益包装为融合创新。

11月5日最新完成[少量固定候选共同视场规划](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261105_近侧共同视场规划/README.md)：
原位置4个yaw共同格均0；随后3个固定平移中仅B1通过：world(4.857774,1.106818,0.219356)m、yaw−1.841417rad，无需额外pitch。
理论共同284格/0.710m²/14.5566%，实际采样/语义Coverage未测；端点净空0.783636m，0.75m连续静态段净空下界0.771136m，原包络R0.482597m。
仅**OFFLINE_GEOMETRY_PASS**，Gazebo/采集/模型/融合/运动0，原图和接近点BLOCKED、导航安全UNKNOWN。下一轮固定3源入口已准备但未运行；新FAST-LIO局部odom不可直接拼旧图，联合评价须验收估计坐标注册，不能GT对齐制造地图收益。

11月5日最新完成[近侧观测链路与固定下俯预检](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261105_近侧地面观测链路定位/README.md)：
固定原P1/机器人/1,951格参考区，原32云有388个近侧地面端点命中233格，但共同RGB输入、有效floor和区域事件均0。
1,455格在LiDAR角域外，263格有角域机会却未实际命中（不强称遮挡）；原32个RGB源参考中心均视场外。
原位置/yaw只预检既有下俯+0.30rad，完整参考区仍被视锥排除。因此没有启动Gazebo或补采，无新源/推理/地图更新，原keys/alpha精确复现。
**BLOCKED**：先改变观察位置/朝向或传感器覆盖关系建立共同观测；本轮未选新站位、不试更多角度、不改模型/融合/同侧/规划参数，无Nav2或运动。

11月5日最新完成[P0同侧约束最小工程回归](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261105_P0同侧约束最小回归/README.md)：
当前安装入口指向工作区源码，相关当前参数与冻结记录一致；直接调用原方法，P0/P1仍拒绝32/30，合法接近点均0。
无确定坐标、符号或公式错误，零在线代码修改；两次历史chair功能成功点的同侧／距离／高度分支仍通过，9项定向单元回归通过。
当前门槛**BLOCKED**：定位准确的P1近侧地面支持缺失；完整分层代价地图／路径及真实机身安全UNKNOWN，不把净空代理或历史到达当PASS。
唯一先解决阻碍是目标机器人一侧的地面可通行证据覆盖；不调角度、不关同侧，不运行Gazebo/Nav2或运动，不为无bug强行修复。
阶段暂停新融合与候选算法探索，优先正式可评价闭环；仅后续取得合法接近点PASS才建议一次Gazebo chair导航。

11月4日最新完成[固定26邻接与同侧几何核查](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_26邻接候选与同侧几何核查/README.md)：
同3,841格／157格候选，原1个混簇拆为9片，已知实例混合1→0；7片chair定位、2片table误报，四椅碎裂3/2/1/1，覆盖不增。
原接近点规则为3片生成点，其中1片是桌体；同一静态collision保守足迹代理没有认证任一原floor路径，不代表真实动态不可通行。
原P0/P1的32/30个floor cosine全部负；169个全图合格floor中P1同侧0，原公式／坐标未发现确定错误。
GT仅归因：P1近侧满足距离的代理可达区域4.8775m²在冻结图完全无体素列，不能以关闭同侧代替地面证据。
保留固定26为局部基线，停止新候选／代表点／阈值搜索；唯一下一开发方向为独立几何可通行支持与接近点足迹／路径验证接口。
本轮无在线代码、融合或视觉模型修改，无新增观测、Gazebo／Nav2或运动；历史建议按时间保留，以本段及PROJECT_STATUS当前待办为准。

11月4日最新完成[冻结chair候选P0/P1与实例归因](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_冻结候选坐标与实例归因/README.md)：
同图3,841格、同一157格候选；P0原质心／P1最大chair后验格中心到最近chair visual精确距离为0.182542／0.004632m。
P1只读出混簇内一把椅子的局部高概率点，没有分离实例；接近点32／30个floor均被原同侧条件拒绝。
原XY半径图2,793边、无割点或桥边；相同半径XYZ图仍连通。固定6／26格点邻接得到11／9碎片，无直接跨已知实例边，仍含桌体误报和同椅碎裂。
当前保留部分分离几何，不证明能恢复四完整实例；远侧一椅地图表面覆盖仅3.19%。停止代表点公式／B2／阈值搜索，唯一下一方向为保守三维表面片候选表示。
本轮无新实例模块、改融合、推理／采集、Gazebo／Nav2或运动；原函数离线适配及文件检查通过，不替代导航合法性验收。

11月4日最新完成[冻结地图目标决策最小配对](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_冻结地图目标决策/README.md)：
同一现有32源当前映射地图、原聚类及独立厨房表面GT；chair仅保留1个157格混簇，table无候选。
B0最高查询类概率、B1后验熵、B2方位组来源一致性在接受数1时均正确0／错误定位1；32源只组成1个方位组。
质心离最近chair footprint 0.181m，虽74.819%参考支持面积为chair，不能当正确实例目标。
纯函数接近点检查32个floor均被机器人同侧条件拒绝，潜在动作发布0，不能用零发布声称更可靠。
**INCONCLUSIVE**：无排序对、无正确定位候选，bed／no_bed无匹配验收材料；不增B2规则或调阈值，不接导航闭环。
唯一下一项为同图原簇／B0固定的质心与既有最高概率代表体素坐标读出对照；本轮没有采集、推理、改融合／world或执行ROS／Nav2。
以下旧报告的“下一项”按历史时间保留，当前研究重点以本段及PROJECT_STATUS为准。

11月4日最新完成[独立阳台对象冻结泛化测试](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_独立对象冻结读取泛化/README.md)：
一次固定采集21.01sim s/58.07wall s，BalconyTable与两把ChairD，计划3源中2源RGB/后验/LiDAR精确完整；缺失1源不替换、不重采。
原几何分组/裁剪/CLIP代码、文本和0.02准入均不变，14候选接受6：正确纯table2、错误纯wall2、混合未确认2。
潜在支持3294点，已知table142、非table1266、未知1886；严格共同正确89、错误1194，反事实空间并集482格。
wall误接受分数还高于正确桌体；图示证明裁剪里的桌子类别与墙/窗原点支持错配。对象证据没有写入地图。
**STOP当前候选**，不改阈值、不追加视角或扩全场景寻找收益。完整三源稳定性、floor与纯其他家具拒识仍不可评价，不能包装为泛化成功。
后续唯一方向是低视角可见对象归属与定位适配；当前无训练/Nav2/主算法改动，全部记录和失败日志保留。

11月4日最新完成[几何对象候选＋冻结OpenCLIP读取](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_几何对象候选冻结语义读取/README.md)：
仅用原六帧可观测投影点、估计位姿和机器人标定生成45个类别无关候选，不使用GT、物体ID或家具位置。
6帧均出现纯桌体点支持，同一模型/文本下A 3/3、B 1/3为table top1，原网格和SegFormer同支持均0/6。
潜在table支持1807端点，其中1476严格共同点、1429估计格含真实桌体；没有将类别填满裁剪框。
但领先余弦差仅0.00071–0.00259，全部未过固定0.02准入，实际新增语义输入和地图更新均0，按门槛停止融合。
B两次失败仍有合理桌体区域，指向视觉读取不稳定；36候选无可确定主类，floor/wall支持不足，不能宣称无误传播风险。
无启动、训练或主算法改动。唯一下一项为独立桌体及chair/非桌体负例上的固定准入稳定性验收；
不降低当前门槛，不继续视角/提示搜索，不立即开展全场景ScanNet++或Nav2对比。

11月4日再复用这六帧完成[冻结前端能力与GT输入上界](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_冻结前端能力与GT输入上界/README.md)：
一个已缓存OpenCLIP模型、固定通用文本、6整图＋72区域，所有区域table top1为0；整图A有table第2的弱关联，不能当作定位。
CLIP是区域／图像模型，未伪造其像素IoU；未训练、下载权重或重新启动Gazebo。
GT像素替代只作独立诊断：1245／887个严格共同table点中，1199／887可通过原帧内聚合，1153／885同时关联到含table表面的格。
这支持已观测点的前端语义瓶颈；可见表面仍有25.83%／30.85%无同时LiDAR近邻，完整性限制并存。
未生成GT地图或目标。下一方向仅为低视角可见部件到对象语义的任务／域对齐，不立即多模型融合。

11月4日随后完成[一次冻结前端俯仰视角对照](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_冻结前端俯仰视角对照/README.md)：
同一起点A水平／B抬头−0.30rad各3源，实际pitch−0.004／−0.314rad，稳态机身中心差3.64mm。
38.015sim s／88.899wall s采集完成后恢复水平并关闭；Nav2、查询、goal均未启动。
两组table像素与三维点的项目top1正确数均0；共同table命中1245→887，固定table输入格覆盖32.2506%→27.6552%。
根据预设门槛停止，不做四臂地图评价、不追加视角。该三源对照不能与原32源16.5828%覆盖直接比较。
下一方向只保留固定六帧上的低视角可见部件前端语义适配；原图、raw150、点云和全部负结果已留存。

11月4日完成[覆盖分解与一个表面支持候选的M0–M3离线实验](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261104_覆盖分解与表面支持归一化/README.md)，
没有新启动／导航。43.81%固定表面无本轮观测证据、39.07%已观测无有效3D语义输入，
占格预算没有丢失全部有效输入格；Coverage仍16.5828%。候选没有分类纠错，NLL/Brier略差，
16靶点纠正0，首次还新增一格错误后恢复，已明确停止。当时建议的最小俯仰观察已完成上面的负对照；
不将表面支持候选接Nav2或扩到第二真实场景寻找提升。

11 月 3 日完成一次 19.902 wall s 的短时接口启动，Classic 11.10.2／Humble、Small House／Go2：
FAST-LIO、CUDA SegFormer、三维融合均出数据，Nav2 服务就绪；查询与 goal 均为 0，
不构成新导航闭环。代价地图仅 81 个已知格，尚未验收可通行区域。RGB、LiDAR、IMU 和
`/odom/ground_truth` 可用，但相机没有原生深度图或独立语义标签。P3D 的 pose 直接取
WorldPose，配置中的噪声作用于 twist；GT 未进入本轮融合输入。
完整的 87 模型清点、真值缺口与 ScanNet++＋仿真配对方案见
[本机核查报告](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261103_仿真接口核查与论文实验方案/README.md)。
本轮未改算法／world，后续优先补离线真值、同步记录和评分，不以实机为前提。

9 月 16 日和 18 日 chair 历史摘要记录 `SUCCEEDED`；原始 Bag 已于 10 月 11 日删除。
9 月 18 日导航墙钟 178.305 s、
仿真时间 71.080 s，成功后停止。两次路线和录制内容不同，不是性能对照。
完整出处和当前代码待验收项见 [当前状态](PROJECT_STATUS.md)。
下文早期 pilot 是对应日期的诊断，不能覆盖后续结果，也不能证明最新代码已重跑 Gazebo。
现有 Gazebo 配置关闭 RPP 预测碰撞 veto，无碰撞到达仍需独立统计。

## 1. 范围

室内环境按以下顺序接入：

1. AWS RoboMaker Small House：先打通 chair/table 和基本导航。
2. AWS RoboMaker Bookstore：后续验证 table/shelf、多实例和 recovery。
3. AWS Hospital：最后验证 chair/table/shelf/bed 跨场景泛化。

当前代码和证据只覆盖第一项。Bookstore 和 Hospital 尚未接入，不能在结果表中记为支持。

当前实验假设为静态环境：Small House 中目标家具固定，机器人仍可转向或移动。
室内 preset 使用不衰减、无未重见 TTL 的历史记忆；其它 preset 不变。静态专项先
验证目标未动时的短/长不可见空窗与重新可见，不把“椅子被搬走”列入本轮必做范围。
无目标仍发布错误目标及饱和错误可否纠正，属于静态场景下仍需验证的识别/融合问题。
固定数组敏感性与真实转头/遮挡输入实验分别记录；未获得实际图像序列不能声称
完成遮挡实验。规则和定向回归见 [证据预算说明](FUSION_EVIDENCE_BUDGET.md)。

静态发布前确认的有效时间、区域汇总、累计预算、四臂及同实例代理评价见
[STATIC_CONFIRMATION.md](STATIC_CONFIRMATION.md)。`chair_dining_confirmation_clear` 是预设
较清晰的东南视角，并非已证明完全无遮挡；`chair_kitchen_confirmation_table_legs` 为
桌腿视角；`chair_kitchen_confirmation_long_gap` 追加实际移动与 75 sim s 空窗。
这些 case 保存同帧 RGB/后验、投影和 TF，可在停止后运行离线几何归因。
原模型原点指标保留，新增视觉包围盒中心和表面指标；二者都不替代严格逐点真值。
八臂记录、图表及限制见 [2026-10-07 静态确认摘要](results/indoor_static_confirmation_20261007/README.md)。

## 2. Indoor-7 ontology

| Project class | Navigation role | Queryable |
| --- | --- | --- |
| floor | traversable | false |
| wall | structural_obstacle | false |
| door | transition | false |
| chair | object_goal | true |
| table | object_goal | true |
| shelf | object_goal_structural | true |
| bed | object_goal | true |
| unknown | unknown | false |

后端按 navigation role 判断通行性，不把 `road` 写死为唯一可通行类：

```text
outdoor13: road  -> traversable
indoor7:  floor -> traversable
```

`road` 与 `floor` 仍是不同语义类别。Profile 还绑定类别顺序、查询别名、posterior 通道数
和 checkpoint 能力；切换 profile 必须重启语义地图。

## 3. 共享架构

室内没有复制一套算法节点。`semantic_sim.launch.py` 根据 profile 选择 world 与参数：

```text
Go2 + RGB/Livox/IMU
  -> startup sensor gate
  -> FAST-LIO
  -> SegFormer full project posterior
  -> GA-BSVM
  -> semantic map/query/safe approach
  -> optional Nav2 + active perception
```

启动门等待 active 控制器、连续稳定 IMU 窗口和新鲜非空 LiDAR，再启动 FAST-LIO，避免
Go2 出生/落地瞬态进入重力初始化。组合入口中 `rviz` 参数的父子 launch 同名覆盖已修复；
`rviz:=true` 现在传给延迟启动的 FAST-LIO，而 Go2 自带的重复 RViz 保持关闭。

`navigation_enabled:=false` 仍运行 SegFormer 与 GA-BSVM，适合键盘观察和建图；
`navigation_enabled:=true` 才同时启动 Nav2、Goal Bridge 和主动感知速度门。
主链与 Nav2 就绪后可用 `ros2 run semantic_mapping semantic_query chair` 直接触发整条
查询到导航链；监听 target/goal topic 只用于诊断。
同类目标超过一个时，GA-BSVM 按候选簇评分排序；首选簇无法生成满足语义接近约束的
goal 时最多再尝试一个候选簇，仍找不到时才保持查询待重试状态。候选确认可行前不会
发布 target pose，避免 benchmark 把失败候选记录成目标。

## 4. 文件归属

### Gazebo 资产

Small House 的 world、models、许可证和来源记录属于机器人仿真 package：

```text
/home/yk/ws/src/unitree-go2-ros2/robots/configs/go2_config/
  worlds/aws_robomaker/small_house/
```

固定来源为 AWS 官方 `ros2` 分支 commit
`ff9631ca6d1db9c1ba656498151464b5ab74aafe`。原始 world 保持不变；
`small_house_no_bed.world` 是用于 world-absent 负例的单差异派生文件。

### Benchmark manifest

静态实验说明属于算法评测 package：

```text
/home/yk/ws/src/semantic_mapping/config/benchmark/small_house_manifest.yaml
```

它记录目标模型名与 SDF pose、机器人起点、case、随机种子和 checkpoint。通俗地说：
world 是“考场”，manifest 是“试卷和标准答案”；把试卷放在 `semantic_mapping` 中，算法
版本与评测定义才能一起审查，同时不污染 Go2 的通用场景资产。

### 运行结果

一次运行的 `result.json`、ROS logs 和 simulation log 放在：

```text
/home/yk/ws/indoor_benchmark_runs/<world>/<run-id>/<case>/
```

这里是和源码仓库分开的实验产物目录。可以重新开展实验，但已有录包和批次记录是独立历史证据，不能用新结果覆盖。源码中的 `docs/` 只保存本文这种精简结论，不保存
日期化原始日志目录、诊断压缩包或大 JSON。

## 5. 模型能力门

| Checkpoint | Indoor-7 原始标签支持 | 用法 |
| --- | --- | --- |
| Cityscapes B0 | 只有 wall 重合 | 室内目标查询应 unsupported/fail closed |
| ADE20K B0 | floor/wall/door/chair/table/shelf/bed 全部存在 | 当前室内默认模型 |

当前 ADE20K revision 为 `489d5cd81a0b59fab9b7ea758d3548ebe99677da`。

“checkpoint 有标签”只表示可以合法聚合相应 posterior，不表示模型能在 Gazebo 画面中稳定
识别该物体。当前 chair 有可用预测，table 证据明显不足；没有用 CLIP 输出替代 SegFormer
正例。若后续更换或微调模型，仍必须从 raw classes 聚合完整 posterior，并重新做能力门验收。

## 6. Ground Truth 与指标

同日后续已完成[当前映射三组基线及49／112例精确归因](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261103_当前映射基线与精确归因/README.md)：
仅补算原32源＋3诊断帧，GT、ROI、体素与关联不变，新增匹配先验／浓度平均。
完整方法无额外纠错，匹配后概率差距很小；全ROI覆盖仍16.5828%，不列为全场景正式成绩。
该批当时建议B的表面支持归一化：26点有跨表面片贡献翻转证据，
其中10点与已知资产差异同组。11月4日已实际检验其余16靶点，纠正0，候选停止；不再作为待实施方向。

11 月 3 日新增[厨房最小独立语义评价](/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261103_厨房最小独立语义评价/README.md)：
11个实例的visual表面、27971个固定样本及3帧独立二维标签，评测GT不进入融合。
源定义见 [kitchen_semantic_reference.yaml](../config/benchmark/kitchen_semantic_reference.yaml)。
32源历史输入下平均／完整方法面积Coverage同16.5828%，五类全域mIoU5.6123%／5.6229%，
相互纠正与损伤均0；旧缓存未含desk映射修正，不是当前完整前端成绩。
RGB取visual、LiDAR打collision，细家具处已确认两种网格不一致，须与真正遮挡分开；
这套局部参考不替代全场景GT，也不能与旧端点评分直接比较。

Small House manifest 当前包含 8 个 chair 和 3 个 table。11 月 3 日资产清点另见一个
未登记的 ReadingDesk，按统一 desk→table 定义独立核定后应补入评价；5 个 door 可用于
语义评价但当前不可查询。没有明确 shelf/bookcase 模型，ShoeRack 是否归 shelf 仍待核定。
pose 来自 world/SDF 顶层
model pose，属于模型原点，不是网格几何中心或可见表面。因此当前 target error 记为目标
估计到最近同类 SDF 模型原点的距离，并明确保留这一口径。

正式实验计划记录：

- `E_target`：目标估计与 GT 的距离；
- approach distance：goal 到目标真实表面或目标 cluster 的距离；
- Valid Goal Rate：goal 是否位于有效 traversable 区域；
- Collision-free Goal Rate；
- Navigation Success、SPL 和 Collision Rate；
- False Goal Publication Rate。

尚未取得独立证据的指标必须写 `not_evaluated`，不能从截图或算法输出反推 GT。

## 7. 已有证据与当前结论

- 历史负例覆盖 floor 不可查询、无 bed 场景、profile 外 car、checkpoint 不支持 table。
- chair 已有 9 月 16/18 日到达与停止记录；出处、适用版本及性能基线见
  [当前状态](PROJECT_STATUS.md#保留的室内实验依据)。
- table 历史正例未形成满足门限的目标簇；不能从 accepted 回执推断检测或导航成功。
- 10 月 3 日当前代码 `chair_kitchen_mapping_pitch` 完成目标、到达与停止的功能验收：
  目标 XY 误差 .068 m，GT 距 goal .254 m，5 sim s 停稳通过。结果与全部失败尝试见
  [本机批次](results/indoor_gazebo_20261003/README.md)。
- 重复性、碰撞率、SPL、有效接近点及主动减速收益统计尚未完成；远处投影错目标仍需处理。

已删除的早期 pilot 不作为当前结论依据。手动建图后导航与 runner 固定起点/观测窗口
是不同实验流程，结果分别记录。

## 8. 下一步验收

10 月 7 日已有 `chair_kitchen_motion_revisit` 的实际移动回看记录与固定输入回放，
本机批次为 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261007_motion_revisit/`；
10 月 11 日后只有 `run_04` 保留完整输入，其余记录保存在压缩结果与原汇总中。
三次固定发送频率的相同程序均到达并停稳；目标原点误差 .438—.668 m，有真实空窗，
但未回原位或证明同实例重确认。慢/不衰减的反事实比较仅验证融合、候选与语义接近点，
不能当成三种策略的导航成功率；慢衰减的在线闭环、实际纠错与搬动物体均未测试。

### 首轮输入表示对比

用户已报告手动建图和椅子导航跑通；上文历史失败记录不代表该次手动运行。
自动 runner 使用固定起点和观测窗口，仍需独立复验，不能把手动成功直接计入其结果。

runner 支持 `--fusion-input full_posterior`（默认）与
`--fusion-input hard_mask_confidence`。前者使用完整项目概率，后者使用现有的最高类别与
置信度接口，将剩余概率均分给其他类别。两者沿用同一模型、融合算法和导航速度链；
这是一项端到端输入表示对比，不是可靠度加权消融。两条路径的同步输入数量不同，
严格的同帧融合精度实验还需要固定输入数据。

在通用 ROS 环境准备完成后，运行一对独立仿真：

```bash
cd /home/yk/ws/src/semantic_mapping
export HF_HOME=/home/yk/ws/.cache/huggingface
export ROS_DOMAIN_ID=217
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11358
RESULT_ROOT="/home/yk/ws/indoor_benchmark_runs"
PILOT_ROOT="$RESULT_ROOT/aws_small_house/$(date +%Y%m%d_%H%M%S)_fusion_input"

ros2 run semantic_mapping run_indoor_semantic_benchmark \
  --manifest config/benchmark/small_house_manifest.yaml --case chair_kitchen \
  --fusion-input full_posterior --output "$PILOT_ROOT/pair_01/full_posterior"

ros2 run semantic_mapping run_indoor_semantic_benchmark \
  --manifest config/benchmark/small_house_manifest.yaml --case chair_kitchen \
  --fusion-input hard_mask_confidence --output "$PILOT_ROOT/pair_01/hard_mask_confidence"
```

先检查两例是否进入查询阶段，再决定是否扩到三对；这是预实验，不是正式统计结论。
每次运行保留 `result.json` 中的 `fusion_input`、实际启动命令、失败原因和原始观测。
同批次的命令记录、CSV 和简短报告放在 `PILOT_ROOT` 下，不另建顶层结果目录。
汇总应区分启动失败、未生成目标、未生成 goal、导航终止和到达，保留所有尝试。
`observed_sim_sec / observed_wall_sec` 可记录为查询期间平均仿真实时因子；10 月 3 日起
正例采用 90 秒仿真查询预算、300 秒墙钟上限，避免低实时因子压缩有效运动时间。
成功后继续观察 5 秒仿真时间，记录新的最终控制命令和 GT 水平位移；最终线/角速度
不超过 0.001 m/s、rad/s 且位移不超过 0.05 m 才判停止通过。查询记录的
`terminal_sim_sec` / `terminal_wall_sec` 是到达终态耗时，`observed_*` 还包含停止窗口。
这一功能链通过不替代正式统计。未独立测量的碰撞率、有效 goal
比例、SPL 和地图精度继续标记 `not_evaluated`。

早期两组预实验未获得相同的观测窗口，也均未验收到达；用户已决定删除这批不适合作
当前结论的记录，因此不再列入结果表。下一轮先固定输入或可复现的建图观测流程，
核查目标与 GT 对齐，并预先规定仿真时间预算及独立的墙钟停滞上限，再扩样本。

### 后续实验

1. 用已验证起点检查相机画面、chair 主导体素和 traversable 支持，获得一个可重复 chair
   到达案例。
2. 对 table 分开记录 raw posterior、项目 posterior、主导体素和聚类门，确定失败层级。
3. 对成功 case 保存小型机器可读摘要，补齐 goal validity、碰撞与 approach distance。
4. 用完全相同的 world、start、query、seed 和障碍条件比较主动减速 OFF/ON。
5. Small House 通过后再增加 Bookstore manifest；Hospital 最后处理。

当前不为了得到“成功”而关闭 checkpoint 能力门、类别主导门或 traversable 要求。Gazebo
专用 Nav2 配置保留点云和语义障碍层，但关闭 RPP 的预测碰撞 veto；真实机继续使用带碰撞
检查的 `nav2_params.yaml`。

### 公共接近点流程

公共接近点筛选保留可通行类别、置信度、物体距离和机器人同侧约束，不做候选点或直线路径
净空检查。路径交由 Nav2 规划执行；当前仿真关闭 RPP 碰撞 veto，不能将执行当作净空
证明。室内接近距离下限 1.3 m、期望 1.4 m、搜索半径 2.5 m，要求机器人同侧落点；
实机标定与运动门禁保持关闭。

Go2 平地配置还按机器人 odom z 减名义机身高度 0.225 m 估计地面，接近点 z 须处于
上下 0.10 m 范围。floor 语义不能替代高度条件；高处桌腿等点在实际运行中曾被误选。
这项估计要求查询时机身水平，不适用于楼梯或未知坡面；其它 profile 默认不启用。

`chair_kitchen_mapping_pitch` 是独立建图流程：FAST-LIO 水平初始化并预热后，CHAMP
机身在 3 sim s 内低头 +0.30 rad、保持 10 sim s、3 sim s 恢复，至少等待 5 sim s 并
验证实际姿态恢复水平后查询。传感器外参、真实 MID360 CSV、模型和 Nav2 容差不变。
此流程旨在补齐水平静止时约 2.34 m 内的地面盲区，与原静止查询用例分别报告。
