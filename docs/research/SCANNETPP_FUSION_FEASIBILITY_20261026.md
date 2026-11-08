# ScanNet++ 用于语义融合验证：官方事实与接入边界

核对日期：2026-10-26（Asia/Taipei）。状态：**可行性研究，尚未下载数据、接入或运行实验。** 本文记录官方数据事实、本地代码接入边界和最小实验方案。

**当前执行范围：用户已限定只测试 1–2 个场景，不开展全量或 50 场景验证。用户确认尚未申请官网下载权限；当前浏览器页面也处于未登录状态。因此现阶段完成小样本方案与文件清单，真实数据下载和结果尚未发生。**

写入前已完整读取仓库 AGENTS.md 及 PROJECT_STATUS.md。Git 状态：main，HEAD d3270870c5ad8b0e5179cab87bb9e4ae16abb6f6；工作区原有多项修改及未跟踪文件，本轮保留，仅读取并新增本文。

## 对当前目标的判断

**可以，而且适合把“小幅、跨物体和视角的分类改善”作为主要目标。** 相比单图，它具有真实连续观测、相机几何和独立于本模型预测的场景标注；相比当前只含三四个有效参考类别的局部仿真记录，它能提供更多场景和物体组合。不过，类别丰富只增加检验范围，不保证当前质量权重或融合公式获胜。

最小可行路线是使用 iPhone 的实测 RGB-D 和给定位姿，复用 SegFormer 概率前端及体素融合核心，比较相同输入下的最终正确率和逐类 IoU。这个实验隔离融合层，不要求先把 ScanNet++ 接入 FAST-LIO 或 ROS。当前仓库尚无 ScanNet++ 读取适配器，本轮不是已经开展的数据集验证。

## 可以提供什么

ScanNet++ 同时包含高质量激光扫描、配准的 DSLR 图像、iPhone RGB-D 连续流及室内语义标注，能够支持真实多视角、三维对应下的融合研究。[官方论文](https://openaccess.thecvf.com/content/ICCV2023/html/Yeshwanth_ScanNet_A_High-Fidelity_Dataset_of_3D_Indoor_Scenes_ICCV_2023_paper.html)

当前 v2 为 1006 场景：训练 856、验证 50、语义测试 50，另有 NVS 测试 50。默认数据组约 1.5 TB；不能沿用 2023 论文的早期规模。[官方数据说明](https://scannetpp.mlsg.cit.tum.de/scannetpp/documentation)

| 数据入口 | 官方提供的内容 | 对接时要注意 |
|---|---|---|
| iPhone RGB | rgb.mkv，60 FPS；解码帧 1920×1440 | 按原帧索引和可用位姿对应，不能简单把抽样序号当原序号。 |
| iPhone 深度 | depth.bin；解码为 256×192、uint16 毫米深度，已对齐 RGB | 是真实手机 LiDAR 深度，低分辨率；内参应匹配深度尺寸。 |
| 位姿、内参、IMU | pose_intrinsic_imu.json；含 poses、intrinsic、aligned_poses | aligned_poses 已对齐扫描网格坐标；不要混用 raw ARKit、COLMAP 和 Nerfstudio 坐标约定。 |

表中数据格式依据[官方说明](https://scannetpp.mlsg.cit.tum.de/scannetpp/documentation)。解码和文件路径可核对[官方 iPhone 脚本](https://github.com/scannetpp/scannetpp/blob/main/iphone/prepare_iphone_data.py)与[Scene 文件接口](https://github.com/scannetpp/scannetpp/blob/main/common/scene_release.py)。该脚本包含从 COLMAP 图像清单抽取并按原始帧号重命名的流程；深度解码按原帧索引生成文件。

## 语义标注与评价

官方 3D 语义任务为 top100 类，在 mesh_aligned_0.05.ply 的顶点上计算 IoU；体素或点云方法要把预测映射回该网格顶点。这里的 0.05 表示保留原网格的 5%，不是 5 cm 体素分辨率。匿名顶点由单独掩码排除。歧义位置可有多个 GT 标签；Top-1 命中其中任一标签即可。[官方语义任务](https://scannetpp.mlsg.cit.tum.de/scannetpp/benchmark/semseg)

原始标签到 benchmark 标签使用 metadata/semantic_benchmark/map_benchmark.csv，top100.txt 给出 benchmark 类别。官方 GT 准备流程生成逐顶点标签文件，再交给评价脚本；不要仅依赖可视化语义 PLY 的单个 label 字段来代替完整多标签评价。[工具库语义流程](https://github.com/scannetpp/scannetpp#semantics)、[GT 准备代码](https://github.com/scannetpp/scannetpp/blob/main/semantic/prep/prepare_semantic_gt.py)

**Top-3 规则需要额外核对。** 官网称多标签顶点的全部 GT 应出现在前三预测中；本次读取的 confmat.py 则逐个预测寻找任一 GT 命中，未见“覆盖全部 GT”的显式判断。首个接入版本宜主报 Top-1，固定工具版本；如使用 Top-3，先核对该差异，不自行认定二者等价。[任务说明](https://scannetpp.mlsg.cit.tum.de/scannetpp/benchmark/semseg)、[当前混淆矩阵实现](https://github.com/scannetpp/scannetpp/blob/main/semantic/utils/confmat.py)

验证集可用公开评价脚本在本地评测。正式排行榜的测试标注隐藏，消融须在验证集完成，不能通过反复提交隐藏测试调参。NVS 测试数据不提供扫描网格和手机深度，不适合作为本轮输入。[官方提交规则](https://scannetpp.mlsg.cit.tum.de/scannetpp/benchmark/docs)、[官方数据说明](https://scannetpp.mlsg.cit.tum.de/scannetpp/documentation)

## 数据来源必须区分

官方工具另可从扫描网格渲染 DSLR/iPhone 深度，输出名为 render_depth。该深度与手机 depth.bin 是不同来源；用于隔离几何误差的受控研究可以单列说明，不能混称真实传感器输入，更不能据此声称完整在线建图效果。[官方渲染说明](https://github.com/scannetpp/scannetpp#render-depth-for-dslr-and-iphone)、[渲染配置](https://github.com/scannetpp/scannetpp/blob/main/common/configs/render.yml)

本项目实施时，扫描语义标签应只进入评价。用固定配准和给定位姿比较融合，可研究分类改善；不能顺带证明 FAST-LIO、真实机器人运动或导航收益。手机 IMU 的字段、单位、时钟和重力处理应在真实样本上核对后，才能代入现有运动质量公式。以上是对实验边界的判断，尚未以下载样本验证。

## 访问和小批量准备

官网要求注册账号、登录提交申请，获批后获得个人下载 token；数据使用遵循其 Terms of Use。本轮未登录、未申请、未同意条款或下载数据。[官方访问入口](https://scannetpp.mlsg.cit.tum.de/scannetpp/)

可优先准备少量场景所需的 iPhone、scans、语义 metadata 与 split 文件；不必把全量高分辨率 DSLR 或激光点云作为首轮目标。这是最小实验的准备建议。公开页确认了资产组与逐场景结构；下载器通过登录后的页面提供，本轮未核对其具体选择下载参数，因此不编造 --scene_ids 或 --assets 用法，也不把处理脚本的 scene_ids 配置误当下载参数。[官网](https://scannetpp.mlsg.cit.tum.de/scannetpp/)、[数据结构](https://scannetpp.mlsg.cit.tum.de/scannetpp/documentation)

官方 README 的部分配置路径在当前公开 main 中不能直接取得，实际执行应以拿到的对应版本和脚本帮助为准；本轮没有把文档示例当作已成功运行的命令。

### 仅限 1–2 个场景的最小文件清单

获批后使用官网提供的下载器，只选择固定的一至两个场景。现阶段不预设场景 ID：需要先按官方元数据、预览和标签覆盖选择包含多种现有类别的房间，不能按方法哪组表现更好挑场景。具体按场景/文件选择的命令须读取获批后下载器的帮助再确定。

| 文件组 | 首轮需要的文件或内容 | 用途 |
|---|---|---|
| iPhone 输入 | rgb.mkv、depth.bin、pose_intrinsic_imu.json、rgb_mask.mkv | 真实 RGB-D、相机参数与位姿、采集时间及有效掩码；IMU 字段先核验。 |
| iPhone 相机与索引 | 对应 colmap 的 cameras.txt、images.txt 等小型元数据 | 供官方解码/选帧与相机模型核对，避免原帧号错配。 |
| 场景参考 | mesh_aligned_0.05.ply、mesh_aligned_0.05_mask.txt、segments.json、segments_anno.json；若提供则一并取对应 semantic.ply | 几何关联和语义参考，只进入评价。 |
| 共用 metadata | 类别列表、map_benchmark.csv、top100.txt、场景类型与 split 文件 | 固定类别映射、数据版本和场景来源。 |

以上名称依据[官方数据结构](https://scannetpp.mlsg.cit.tum.de/scannetpp/documentation)。不要求准备全量激光点云、高分辨率 DSLR 或全景图；每个场景的实际下载量和解码空间以授权下载清单为准。先保留单场景原始文件，RGB 可按固定频率解码所需帧，不需先导出完整 60 FPS 图片。

## 本地实现能复用什么

| 现有入口 | 复用程度与必要调整 |
|---|---|
| [SegFormer 单图入口](../../semantic_mapping/offline/segformer_image.py)、[类别映射](../../semantic_mapping/runtime/semantic_profile.py) | 现有 ADE20K-B0 可以产生完整后验；需要固定 ScanNet++ 真值与模型类别的对应表。 |
| [VoxelMap.update](../../semantic_mapping/runtime/voxel_map.py:324) | 已是 NumPy 接口，输入三维点、质量和类别 logits，另有采集时间与源图像身份。RGB-D 可反投影到三维后调用，不必启动 ROS。 |
| [ClassicalPool](../../semantic_mapping/offline/compare_classical_fusion.py:38) | 投票、算术平均、质量平均、RBU 和几何平均规则可复用，保持共享前端和源接纳。 |
| [现有回放器](../../semantic_mapping/offline/compare_classical_fusion.py:131) | 整体入口依赖 Gazebo 阶段、原 validation 文件与源事件，不能把 ScanNet++ 目录直接传入；应新增数据集适配与评价入口，复用内部融合规则。 |
| [原几何参考构建](../../semantic_mapping/offline/prepare_fusion_reference.py:122) | 绑定 Small House SDF 与物体清单，不能用来替代 ScanNet++ 官方标签；需要网格标签到固定评价位置的适配。 |
| [质量因子](../../semantic_mapping/runtime/reliability_factors.py) | 距离、密度和语义项可以计算，但 RGB-D 密集采样与 Livox 不同；原参数的有效性须重新检验。手机 IMU 单位和时序核验前，固定运动项的版本只能称 RGB-D 适配/消融。 |

建议的数据路径：RGB → 同一 SegFormer 后验；实测 depth + 匹配内参 → 相机点；对齐位姿 → 世界点；保存真实源图像身份和时间 → 各融合规则；扫描语义只进入固定参考和最后评价。相机模型、去畸变状态、毫米到米、camera-to-world/逆变换及 RGB/depth 尺寸必须先用实际一场景核对。对齐参数作为共同给定条件，不把该设置称为自主定位验收。

iPhone 的深度尺寸较小，不应把上采样复制出的深度点当作更多独立支持；固定抽帧和深度抽样规则给所有方法。记录每体素点数、有效新源数和预算，让点支持上限是否长期饱和可以检查。保留真实时间戳，不能用重编号帧伪造时间间隔。每帧网络后验只计算一次并缓存，所有融合规则共享，减少计算和比较偏差。

## 类别与评分需要分两阶段

1. **先做自定义共同类别实验。** 可以先复用 indoor7，明确 ScanNet++ 标签、ADE20K 标签与七类之间的映射。沙发、电视、柜体等仍不在现有七类中；若主要目标是更广泛的多物体分类，随后应增加双方均有依据的共同类别，或换成统一标签体系。映射在测试前冻结，不按哪类效果好决定保留哪类。
2. **官方 top100 是另一项交付。** 当前七类输出不能直接报官方 100 类成绩。完整 100 类需要对应的输出体系、类别覆盖和官方逐顶点预测格式；核心可配置 K 不代表前端、profile 和调色板已适配完成。当前模型与官方三维监督模型的排行榜数值也不能直接用来归因融合规则。

自定义实验要区分三种情况：有合法语义但不在选定类别内的“other”、官方未标注/匿名的 ignore、地图尚未覆盖的区域。它们不能合并为一个 unknown 后隐藏错误。若采用“七类+other”，其它类别表面被误报成 chair/table 仍应贡献该类的 FP；同时报告 other 表现和已知类平均指标，避免背景占比主导总体准确率。

主评价建议使用预先固定的 Top-1 类别预测、总体正确率、逐类 IoU 和 mIoU，附覆盖量。官方多标签顶点按其允许集合处理，不强行取第一个标签当唯一真值。若做体素化局部实验，记录边界/混合标签排除量，并明确这是自定义评价；若声称官方成绩，需保留官方全网格与匿名掩码规则，不能只评分方法自己的覆盖交集。

对只研究融合的自定义可见域，可从共同传感器输入和几何定义固定可评价位置，所有方法使用同一域；未覆盖或缺失输出单独统计。不能根据某个方法的置信度或正确性筛掉难点，也不能用“仅覆盖区域准确率”代替全部地图质量。直接统计网格顶点和体素/表面积采样的权重不同，数值应分别命名。

NLL、Brier 和高置信错误作为辅助指标。多标签的“可接受类别集合”不是一个给定类别概率分布，因此标准单标签评分可先限定在预定的无歧义标注子集，报告其数量；不临时挑选最有利 GT 标签计算损失。本轮不把完整校准分析设为“小幅分类改善”主目标的先决条件。

## 最小实验建议

| 阶段 | 建议范围 | 完成信号 |
|---|---|---|
| 场景 A：接通与初步比较 | 一个包含桌椅、书架等多类别的场景；先核对几何，再固定连续片段 | RGB/depth/位姿索引一致，反投影和标签可核验；生成各方法准确率、逐类 IoU、mIoU 与可视化。 |
| 场景 B：第二个案（若取两个） | 另一个物体组合或视角变化不同的场景，名单按元数据和类别覆盖预定 | 参数在进入 B 前冻结；保留全部结果，检查 A 中的趋势是否再次出现。 |
| 交付 | 最多两个场景，不自动扩展数据范围 | 逐场景对比表、共同参考域和覆盖率、典型正确/错误区域以及运行配置。 |

若只有一个场景，首先用预先固定参数做配对比较；若随后用它调参，则结果标为探索结果。若使用两个场景，A 用于接通和必要调试，B 用于冻结后的配对个案。两例可以展示流程与条件效果，不把体素或帧数当作独立场景重复，也不据此声明普遍优越性。当前目标不包含官方排行榜提交或完整 100 类训练。

每个场景让完整方案、类别投票、概率算术平均、质量加权平均、递归贝叶斯、几何平均共享网络、原始深度、给定位姿、有效掩码、源接纳、体素大小和观测窗口。另保留单次/逐帧前端作为诊断。若重新训练前端或增加监督校准，所有方法获得一致条件，不能把前端提升归于融合。

连续顺序和观测长度先固定；若研究错误恢复，可按几何和可见性预定观察区间，不把“这段最终对新方法有利”作为选段依据。结果按场景汇总配对差，并检查类别与视角分层；同一场景内的几十万顶点不是几十万个独立重复。原 Gazebo 三条记录保留为不同传感器条件的回归对照。

官方默认数据组约 1.5 TB，而本轮本机工作盘可用约 348 GiB。本任务只准备获准的一至两个场景所需资产，实际大小与运行时间在拿到样本后测量；本轮未核实登录后下载器的选择参数。原始数据和派生后验/输出需要分别预算空间，解码 RGB、缓存和临时文件不能按压缩下载大小估算。

## 本轮验证状态

完成官方网页和公开工具代码的只读核对，确认题名、当前版本、数据入口与评价口径，并核对本地融合接口、类别范围、现有回放器依赖及磁盘空间；用户将范围固定为一至两个场景后，已收敛实验计划并列出最小资产清单。官网公开页显示下载器需登录获取，当前未登录；用户确认尚未申请权限，因此按场景下载的实际参数和文件大小仍待获批后确认，未尝试注册或接受条款。

本文没有本地 ScanNet++ 样本运行结果，没有修改运行代码、配置或既有实验数据，也没有进行 ROS/Gazebo/硬件操作、提交或推送。文档完成本地路径、内容及空白检查；这不等同数据集接入验收。
