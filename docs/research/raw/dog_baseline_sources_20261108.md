# DOG 外部基线一手来源核查

查阅日期：2026-11-08。本轮仅查阅论文、作者官方仓库/源码及本地历史报告；本轮未下载仓库/模型、安装依赖、训练或运行任何实现。本文的“公开实现可获得”不等于 DOG 本地跑通，更不等于复现论文数值。网站现状未显示的维护/最后提交时间不作推断。DOG 既有 B1 的具体公式与参数须由主协议按本地源码另行对应。

## 分层结论

| 对照 | 官方输入与实现事实 | DOG 可比定位 | 当前复现状态与缺口 |
|---|---|---|---|
| 递归 Bayes | SemanticFusion 式更新为 `p_t(c) = normalize(p_(t-1)(c) * q_t(c))`，均匀先验；独立观测近似。它是融合规则，不自带定位、关联、几何地图和 CNN。[论文 III-C](https://www.imperial.ac.uk/media/imperial-college/research-centres-and-groups/dyson-robotics-lab/mccormac_etal_icra2017.pdf) | 可以在相同 XYZ、位姿、观测概率、更新频率、体素键上做同输入融合基线，明确命名“体素递归 Bayes（DOG 实现）”。若既有 B1 含温度、截断、遗忘或不同先验，必须按实标注，不自动视为标准乘法更新。 | 论文定义明确；本地是否已等价由源码决定。固定 epsilon、归一化、重复观测处理，不能在测试场景调参。不要求重启已 STOP 的 B1 Gazebo 路线。 |
| 完整 SemanticFusion | 官方系统是 RGB-D、ElasticFusion surfel SLAM、Caffe CNN、Bayes 融合，论文另有可选 CRF。公开版仓库保留修改过的 ElasticFusion/Caffe；README 测试环境为 CUDA 8、OpenGL 4.5、旧 GCC，模型为 NYU 13 类，代码限非商业使用。[仓库 README](https://github.com/dyson-robotics-lab/SemanticFusion/blob/master/README.md) | 原系统改变传感器、轨迹估计、关联和地图表示；只能另列完整系统对照。替换为 SegFormer/FAST-LIO/体素融合是改编后端，不能称完整复现。 | 作者公开代码存在。本地已完成统一 SegFormer 改编版 GPU 回放（见下文），但不是完整原版复现；历史报告记录旧 NYU 模型目录 HTTP404，旧 Caffe 路径未构建验收。 |
| ConvBKI 2023 / NeuralBKI | 作者代码 `Models/ConvBKI.py` 的 `forward` 假定点云与地图已对齐；支持 `XYZ+label`，也支持 `XYZ+K类概率`（K+3 列触发 continuous 分支），体素计数后逐类卷积，累积 Dirichlet 参数；可学习单核/分类别/compound 核。[源码](https://github.com/UMich-CURLY/NeuralBKI/blob/main/Models/ConvBKI.py) | 最适合作为未来同输入后端候选：输入 DOG 同一已关联观测流，使用同一体素分辨率、原点和范围；空间核传播是算法本身，不能额外更改上游关联。评价使用相同观测覆盖掩膜；传播至未观测体素另报。 | 作者公开实现，MIT 许可；未本地跑通。其既有实验为 KITTI/SemanticKITTI，README 指向旧 PyTorch 和 Ubuntu20 环境。当前室内八类的适配器、核权重/训练集、类别映射和数值一致性验收尚缺。[仓库](https://github.com/UMich-CURLY/NeuralBKI) [许可](https://github.com/UMich-CURLY/NeuralBKI/blob/main/LICENSE) |
| ConvBKI TRO 2024 / BKI_ROS | 官方默认管线同步接收 LiDAR 点云与 PoseStamped，再调用自身分割网络；README 使用 SPVCNN、ROS Noetic、PyTorch1.12.1/CUDA11.3，发布 KITTI/RELLIS 权重，自有场景位姿经 LIO-SAM 预处理。[节点源码](https://github.com/UMich-CURLY/BKI_ROS/blob/main/EndToEnd/ros_node.py) [README](https://github.com/UMich-CURLY/BKI_ROS) | 默认端到端管线含不同语义前端；直接运行所得结果不是 DOG 同输入融合消融。若只抽取 ConvBKI 层并共用 DOG 观测，可另标注“ConvBKI 后端适配”。 | 有公开实现；README 内旧依赖版本需隔离验证，ROS2 链接只是 PR，不能据此称 DOG ROS2 可直接运行。此次公开根目录未见 LICENSE，标准 `/LICENSE` 返回404，许可尚未核实，不能自动沿用 NeuralBKI MIT。 |
| Kimera-Semantics | 官方 launch 可由配准深度+语义图或双目稠密深度生成 semantic pointcloud，并通过 sensor_frame 使用 VIO 或仿真 GT 位姿；输出语义 TSDF/mesh。README 是 ROS1/catkin，依赖 Voxblox。其仿真 demo 直接用语义图，不能假定这些是模型预测。[launch](https://github.com/MIT-SPARK/Kimera-Semantics/blob/master/kimera_semantics_ros/launch/kimera_semantics.launch) [README](https://github.com/MIT-SPARK/Kimera-Semantics) | Kimera-Semantics 是建图模块，不等于完整 Kimera。用相同位姿、深度和预测语义可比较“建图模块”，但 TSDF 表面关联不同，不能列为严格同体素同关联融合。完整 Kimera 使用视觉惯性前端，应另列异传感器系统对照。[Kimera](https://github.com/MIT-SPARK/Kimera) | 作者公开实现，主仓库 BSD 两条款；依赖/派生文件许可另核对。未本地运行。需 ROS1 隔离环境、八类颜色映射、输入适配、统一表面采样评价；默认彩色标签点云入口没有证明可原样输入 DOG 八维软概率，不能伪称概率证据完全相同。[许可](https://github.com/MIT-SPARK/Kimera-Semantics/blob/master/LICENSE.BSD) |

## 已完成的本地 SemanticFusion 改编实验（不是 B1）

已实际阅读 [20261103 统一前端报告](/home/yk/ws/indoor_benchmark_runs/scannetpp/20261103_SemanticFusion统一前端对比/README.md)。它记录本地 RTX5070 Laptop GPU 实际构建与回放成功，源码在 `/home/yk/SemanticFusion`：保留官方 ElasticFusion 表面地图、SemanticFusion 概率更新，替换 Caffe 为统一 SegFormer 缓存输入，修改现代 CUDA 兼容和分辨率/类别接口；CRF 关闭。数据为一个开发卧室 `06b5863f73`，64 语义帧、1079 几何帧，外部 COLMAP 位姿，256×192 共同去畸变；VoxelMap 仅64帧语义点。因此可称“统一前端/给定位姿的 SemanticFusion 建图后端改编对照”，不得称原版 CNN+SLAM 完整复现，且不是同地图关联的纯融合消融。

历史表中全域七类 mIoU：适配 SemanticFusion 29.210%、GA-BSVM 33.048%、平均39.482%；共同域分别33.537%、34.085%、41.855%。这是原报告历史数值，本轮未重跑。它仍显示平均最强，单开发场景不支持泛化；两后端计时边界及CPU/GPU不同，不支持速度优势。协议应把此真实运行证据单列，并保持与递归Bayes B1身份不同。

## 建议纳入协议的硬边界

1. 当下优先已缓存的平均融合与 GA-BSVM；若现有缓存有递归 Bayes，可保留为历史对照，但先确认其精确定义。不要因这一调研恢复已 STOP 的 B1 补采。
2. ConvBKI 只有完成八类输入适配、训练/验证场景隔离和本地数值检查后，才可进入同输入算法表；未训练固定核只能叫固定核 BKI 消融，不能替代学得核 ConvBKI 的完整主结果。原室外权重直接迁移最多是明确标注的域外迁移诊断。
3. ConvBKI 学习核必须用与 E2/E3 相同隔离原则的数据；公开代码不等于免训练。固定所有方法的观测预算、位姿、空间离散化和评测域，并单列依赖学习的数据量与计算成本。
4. 完整 SemanticFusion/Kimera 的系统比较允许其原生几何表示，但需要独立表格：相同场景与可获取传感器包、同标签集合和真值、同硬件预算与导航任务；分别报告原生估计位姿与公共位姿诊断。不能把异传感器系统差异归因到融合公式。
5. 外部系统仿真 GT 语义只能作 oracle 上界；正式预测对比不能一方用 GT、一方用 SegFormer。未支持某输入或类别时填“未实现/未验证”，不填0分也不虚构复现结果。

补充一手论文：
- [SemanticFusion ICRA2017](https://arxiv.org/abs/1609.05130)
- [ConvBKI ICRA2023](https://arxiv.org/abs/2209.10663)
- [ConvBKI TRO扩展](https://arxiv.org/abs/2310.16020)
- [Kimera ICRA2020](https://arxiv.org/abs/1910.02490)
