# 提交前原地验证之上的方法层面候选（第二轮）：调研与开发集离线估计（2026-11-21）

日期：2026-11-21，Asia/Taipei。本文做了三件事：文献核对、开发集离线统计，以及在开发集已存图像上离线重跑检测器（YOLO-World V2 和 CLIP）。没有运行仿真，没有改仓库代码，没有 git 提交。仓库 `semantic_mapping` 在分支 `g3-verify`，HEAD 为 `4910472fc461231aff08f0456071bc4c1f4714f2`，工作树里有 44 条既有未提交改动，本文不涉及它们。临时脚本和中间结果都放在 `/tmp/dogres2/`，不在仓库内。

标记沿用第一轮 [DOG_METHOD_INNOVATION_OPTIONS_20261119.md](DOG_METHOD_INNOVATION_OPTIONS_20261119.md)：

- **【核】**：已对照一手来源核实。来源包括 arXiv 摘要页或 HTML 全文、官方仓库 README、本仓库代码和批次文件。
- **【推】**：本文的推断。
- **【未核实】**：没能打开一手来源。

文献核对由一个子代理用 `curl` 抓取 arXiv 页面完成，副本存于 `/tmp/dogres2/lit/`。其中 CLOSER、MetaDetect、Qwen2.5-VL README、SmolVLM 这几条，我又在本地副本上复核了关键句。

> **泄漏约束**：本文的全部效果数字只来自开发集，即原场景的 G3.4 B、G3.6/G3.8 的 original 回合，以及 G3.9 C 的 c1–c3。没有读取 G3.6、G3.8、G3.9 D 任何 v4–v6 回合的记录，也没有在上面计算新方法。唯一碰到 v4–v6 的地方，是读了 `20261116_G3.5_布局变体重建/placements.csv` 里变体放了哪些模型（第 3.1 节），没有读任何结果。

## 摘要

**总体判断：五个方向中，没有一个在开发集上同时满足"错接受不增加"和"真目标接受有净收益"。按现有证据，我不认为其中任何一个值得作为论文的主方法贡献再开闭环。** 如果仍要做，只建议下面两项，而且都应先过离线门槛：

- **首选**：c 的窄化版本，"转身失败时用历史帧回溯验证兜底"。它只替换 `spin_aborted` 时的 NO_EVIDENCE，不改正常的 P0 判定。
- **备选**：d，"仅在 margin 不确定带内调用本地小 VLM 复核"。下文写明了它的离线 go/no-go 检查。

各方向的依据如下，数字均来自开发集。

1. **a 学习式对比门控：不成立。**
   - 用 V2 对候选框的完整 155 维分数向量训练逻辑回归。按"留一实例"交叉验证时，电视柜被接受 **35/44** 个视点（单独使用时）；P0 只接受 **3/44**。
   - 只用分组统计量（8 个特征）时也接受 25/44。
   - 原因：开发集只有 **1 个**强易混实例（`TVCabinet_01_001`）。留出这个实例后，训练集里就没有会被 V0 认成 table 的柜类。G3.9 C 的 88 个柜类易混视点都没过 V0，没有任何特征可学。
   - 叠加在 P0 上（P0 ∧ 学习门控）时，在真目标损失不超过 3 个视点的约束下，电视柜错接受仍是 3/44，长椅仍是 3/46，没有增益。
   - 让同一实例的其他视点进入训练（按视点 5 折），稀疏模型能把电视柜降到 0/44。但留出变体 v4–v6 放的正是**同一个 CAD 资产** `aws_robomaker_residential_TVCabinet_01`，所以这种"有效"是资产级泄漏。
2. **b 几何–语义一致性（AABB 尺寸先验）：不成立，并且实际起作用的信号就是用户否决过的"桌下镂空"。**
   - LiDAR 实例 AABB 只覆盖物体的局部碎片。电视柜长边中位数 0.25 m；ChairD 顶高中位数 0.43 m，而 GT 为 0.78 m。
   - 电视柜顶高中位数 0.41 m，落在桌类目标的 0.29–0.51 m 之间。
   - 去重后真桌对电视柜的 AUC：长边 0.23、高度 0.15、顶高 0.22，方向全反。唯一可分的是"AABB 最低点离地高度"（AUC 0.77）。它衡量的是"贴地处有没有点"，本质上就是桌下镂空。
3. **c 探索途中的历史帧证据：离线可行，这一点纠正了第一轮的结论。效果有得有失。**
   - 每个回合 `result.json` 的 `recording.trajectory.estimate`（FAST-LIO，约 10 Hz）加上 URDF，就能重建每帧相机位姿。用它重投影 1080 个原地验证帧的 AABB，与检测器当时记录的投影框相比，最大像素误差中位数 **0.50 px**（90% 分位 0.84 px）。
   - 历史帧很充足：候选被选中前，同类 V0 命中帧的中位数为 37（桌）到 122（电视柜）。但方位多样性低，≥20° 的不同方位中位数只有 1 个，实际是"多距离"而非"多视角"。
   - 只取 ≥2.5 m 的 6 张历史帧做 P0 判定：电视柜 **3/30→0/30**。代价是 static 臂桌类真目标 **10/33→3/33**，椅子 29/42→28/42。
   - 最接近的先前工作是 CLOSER（arXiv 2610.28476）。它在 Go2 上做了候选跟踪、证据缓存、多样性门和 VLM 三态融合，重合度高。
4. **d VLM 不确定带复核：本机无法实测。** Hugging Face 不可达（`curl` 超时），本地也没有 VLM 权重。
   - 开发集上，不确定带 s∈[−0.3, 0.1) 覆盖 191/978（19.5%）个视点，**3 个电视柜 P0 错接受全部落在带内**；3 个长椅错接受中只有 1 个落在带内。
   - 闭环中 GPU 占用峰值约 4.4 GB（共 8 GB）。Qwen2.5-VL-3B INT4 的理论下限为 1.44 GB，官方注明实际至少 ×1.2，放得下；BF16 的 5.75 GB 放不下。
5. **e 异构第二意见（本地 CLIP ViT-B/32 裁剪分类，作为 d 的廉价替身）：总量上看似有利，按来源拆开后在闭环类数据上是负的。**
   - 带内用 CLIP 替代 P0 判定、帧阈值 −0.1 时，合计结果为：电视柜 3/44→1/44；桌类真目标 58/261→81/261；椅子真目标 321/459→296/459。
   - 按来源拆开：桌类的增益**全部**来自 G3.9 C（26/177→50/177），原场景 31/84 对 32/84，持平；椅子的损失主要来自原场景（79/151→58/151）。

---

## 1. 候选总表

| # | 候选 | 一句话 | 最接近的先前工作（【核】） | 开发集离线结论 | 新实验量 | 对 2027-01 的风险 |
|---|---|---|---|---|---|---|
| **a** | 学习式对比门控 | 用 V2 对候选框的 155 维分数向量或分组统计训练小分类器，代替 max−max margin | MetaDetect（2010.01695，学习式 TP/FP 元分类）；Contextual Rescoring（1912.12290）；CLOSER 的融合 MLP | **不成立**：留一实例时电视柜被接受 25–35/44（P0 为 3/44），叠加在 P0 上无增益 | 若硬做，需要新布局 v7–v9 并换易混资产，同时需要能骗过 V0 的新资产（C 段显示很难找到） | 高 |
| **b** | AABB 尺寸/高度先验门控 | 把 LiDAR 实例 AABB 与类别尺寸先验比对 | OpenSight（ECCV 2024，LLM 尺寸先验筛 3D 框）；OVM3D-Det（2411.15657） | **不成立**：AABB 是局部碎片；唯一可分的特征是"贴地最低点"，即镂空 | — | 高，并触碰否决方向 |
| **c** | 历史帧回溯验证 | 用位姿索引的历史关键帧，懒惰地跑 V2，不停车 | **CLOSER**（2610.28476，Go2 实机，证据缓存 + 多样性门 + VLM）；ZONDA；DRIVE-Nav | **可行，有得有失**：电视柜 3/30→0/30，static 桌真目标 10/33→3/33 | 窄化为兜底：闭环 72 回合约 9 小时；先补记一项字段（第 4.3 节） | 中 |
| **d** | 不确定带 VLM 复核 | 只在 s 落在 [−0.3, 0.1) 时调用本地小 VLM | CLOSER（每个候选都调 VLM，7B 需 17.2 GB）；TriHelper；RTNav；Fast–Slow ReAct | **未实测**：带内覆盖 19.5% 视点，包含全部 3 个电视柜错接受 | 先离线：下载 VLM 后，对 191 个带内开发视点跑一遍（<1 小时）；通过后闭环 72 回合 | 中，主要取决于能否下载模型 |
| **e** | 异构第二意见（CLIP 裁剪） | 带内用 CLIP 对同一 155 词表打分 | DetPO（SigLIP/VQA 重打分，GitHub README）；VLFM 的 BLIP-2 选项（旧调研） | **按来源拆开后为负**（见上） | 已离线完成 | — |

---

## 2. 本地数据与开发集构造（【核】）

### 2.1 开发集

由 `/tmp/dogres2/build.py` 汇总为逐帧表 `/tmp/dogres2/frames.json`。

| 来源 | 路径 | 视点级单位 | 标签 |
|---|---|---|---|
| G3.4 B（static 首/次视点） | `20261115_G3.4_发现位姿受控对比/viewpoint_evidence.jsonl`；`pred/*_V2.jsonl` | 每个事件的每个 static 视点（6 帧） | `truth_group`：同类 ≤1.5 m 为 target；`confuser` 为 TVCabinet_01_001 和 NightStand_01_002；其余为 other |
| G3.6、G3.8 original（static 与 near） | `…/runs/original/trials/*/attempt_*/run/record_dir/verify.jsonl`；`scores/verifications.csv` | 每个验证请求（6 帧） | 最近 GT 同类且 ≤1.5 m 为 target；table 查询最近为 TVCabinet 为 confuser；其余为 other（含 G3.2 记录的串框噪声） |
| G3.9 C c1–c3 | `20261119_G3.9_层级划分与保形校准/C_calibration/viewpoints.csv`；`screenshots/c*_evidence.jsonl`；`pred/c*_V2.jsonl`；图像在 `frames/` 与 `capture/{c2,c3,c3_repair}/frames/` | 每个视点（6 帧） | 截图核实的 target/confuser，`unclear` 剔除 |

参与 a、d、e 评估的视点共 978 个，按查询和组计数如下：

| 查询 | 组 | 视点数 |
|---|---|---|
| chair | target | 459 |
| chair | 长椅 | 46 |
| chair | NightStand | 11 |
| chair | other | 37 |
| table | target | 261 |
| table | TVCabinet | 44 |
| table | C 段柜类 | 88 |
| table | other | 32 |

- **P0 精确复现**：已归档的 2,417 帧 margin 全部复现（误差 <1e−6）。
- **V2 稠密分数**：`/tmp/dogres2/dense.py` 在 4,993 个有 V0 候选的帧上重跑 `yolov8l-worldv2.pt`（155 词，conf=0.25）。在 NMS 之前截取每个 anchor 的 155 类 sigmoid 分数，对与候选框 IoU≥0.5 的 anchor 逐类取最大值，得到 155 维向量。
  - 单帧推理中位数 **14.9 ms**（RTX 5070 Laptop，单独运行）。
  - PNG 来源（G3.4 B、C）重跑后的 P0 margin 与归档逐帧一致：G3.4 B 1575/1575，C 2576/2576。
  - 闭环帧只存了 JPEG（q85），重跑结果与归档有差异。帧级判定一致 752/842（89%），视点级多数帧判定一致 135/145（93%）。这只是离线评估的误差来源；在线实现会直接用原始图像。

### 2.2 一个需要更正的第一轮结论

第一轮第 1 节 C6 写"`frames.jsonl` 没有逐帧相机位姿，也没有 rosbag，C6 离线不可行"。**这一条不对。** 每个回合的 `run/result.json` 都存有以下内容（`recording` 字段）：

- `trajectory.truth`：世界系，10 Hz；
- `trajectory.estimate`：FAST-LIO 在 odom 系下的估计，中位间隔 0.1 s，99% 分位 0.3 s；
- `camera_info`；
- 同目录下的 `robot_description.urdf`。

G3.2 和 G3.4 的脚本已经用过这一点（`20261115_G3.4_发现位姿受控对比/scripts/camera_poses.py` L77–98）。本文用"estimate 线性插值 + SLERP × URDF base→optical"重投影原地验证帧的 AABB，与检测器在线记录的 `projected_box` 相比，最大像素误差中位数 0.50 px，90% 分位 0.84 px（n=1080）。G3.8 original 只有 `static_rule_start_1_s27` 缺 `result.json`。

### 2.3 一个与本文无关、但会影响后续运行的代码事实

`semantic_mapping/runtime/ovn/verification.py` 的 `DEFAULT_VERIFICATION_PARTITION = 'P1'`（L17），`detector.py` 把它当作参数默认值（L91–92）。而决策记录中 G3.9 D 的结论是"主规则保持 P0"。今后的任何闭环都要显式传 `verification_partition:=P0`，或者改回默认值。

---

## 3. 逐项评估

### 3.1 a 学习式对比门控——不成立

**方法（离线实现于 `/tmp/dogres2/gate.py`、`gate2.py`）**：

- 帧级逻辑回归（Newton 法，L2 正则），chair 与 table 分别训练，比较三种特征：
  1. **sparse**（8 维）：在归档 V2 检测（≥0.25）中，与候选框 IoU≥0.5 的各组最大分。组的划分为：Q（P0 查询组）、H（P1 新增的下位词）、C（同级易混）、B（其余），另加重叠框数和 top-1 所属组。
  2. **dense**（6 维）：在 155 维稠密向量上取 Q/H/C/B 各组最大值的 logit、top1−top2 的 logit 差、argmax 是否属于 Q。
  3. **full**：155 维稠密向量的 logit。
- 视点判定沿用 ≥4/6 帧通过。帧阈值在每个查询内搜索，使真目标视点接受数不低于 P0（单独使用时），或比 P0 少不超过 3 个（与 P0 取与时）。注意这一步在测试折上选阈值，偏乐观。
- 交叉验证分两种：**留一实例**（LOIO），按 GT 实例名分折；**按视点 5 折**，同一实例的不同视点可以同时出现在训练和测试中，偏乐观。

**结果（视点级 ACCEPT 数/视点数）**：

| 组 | P0 | sparse LOIO | dense LOIO | full LOIO | P0∧sparse LOIO | P0∧full LOIO | sparse 5 折 | P0∧full 5 折 |
|---|---|---|---|---|---|---|---|---|
| table：TVCabinet | 3/44 | 25/44 | 35/44 | 35/44 | 3/44 | 3/44 | **0/44** | 1/44 |
| table：真目标 | 58/261 | 59/261 | 65/261 | 79/261 | 55/261 | 55/261 | 67/261 | 58/261 |
| table：other | 18/32 | 18/32 | 22/32 | 21/32 | 18/32 | 18/32 | 3/32 | 18/32 |
| table：C 柜类 | 0/88 | 0/88 | 0/88 | 0/88 | 0/88 | 0/88 | 0/88 | 0/88 |
| chair：长椅 | 3/46 | 6/46 | 12/46 | 12/46 | 3/46 | 3/46 | 6/46 | 3/46 |
| chair：NightStand | 0/11 | 0/11 | 2/11 | 2/11 | 0/11 | 0/11 | — | — |
| chair：真目标 | 321/459 | 324/459 | 355/459 | 357/459 | 318/459 | 321/459 | 330/459 | 321/459 |

**解读**：

1. **电视柜类强易混物的训练样本不够，并且无法补足。**
   - 开发集里会被 V0 认成 table 的柜类只有 `TVCabinet_01_001` 一个实例：G3.4 B 有 23 个事件、去重后 7 个，闭环 original 有 30 个请求。
   - G3.9 C 的 TVStand、WhiteCabinet、Drawer 共 88 个视点全部 NO_MATCH（第一轮第 2.2 节与 G3.9 C 审核），在门控这一层没有任何样本。
   - 留出这个实例后，分类器学不到"柜类标签高 → 拒绝"。手工 P0 之所以能泛化，是因为 `buffet, counter, sideboard`、`cabinet` 按构造就属于非目标组。
2. **只有在"见过同一资产"时，学习式门控才优于 P0**（按视点 5 折：sparse 0/44）。但 v4–v6 放置的正是同一个 `aws_robomaker_residential_TVCabinet_01`（【核】`20261116_G3.5_布局变体重建/placements.csv`：每个变体有 `G35_v*_TVCabinet_01_01/02`）。在 v4–v6 新种子上检验这样的模型，等于"训练集和测试集共用易混资产"，审稿人一定会质疑。
3. **在 P0 之上叠加没有增益**：LOIO 下电视柜和长椅的错接受都没有下降。
4. **"下位词分布"这一特征确实存在，但方向与预期相反。** dense LOIO 对桌类真目标比 P0 更宽松（65–79 对 58），对易混物也更宽松。这与 G3.9 D 中 C1 失败的机理一致：易混物上恰好会出现下位词，学到的"下位词 = 目标"的权重会泛化到易混物上。

**先前工作【核】**：

- MetaDetect（Schubert 等，[arXiv 2010.01695](https://arxiv.org/abs/2010.01695)）用逐框的可解释统计量训练元分类器，区分 TP 和 FP。它与 a 几乎同构，区别只在于它面向闭集检测器，监督信号是 IoU。
- Contextual Rescoring（Pato 等，CVPR 2020，[arXiv 1912.12290](https://arxiv.org/abs/1912.12290)）用置信、类别、位置对检测重打分。
- CLOSER（[arXiv 2610.28476](https://arxiv.org/abs/2610.28476)）用融合 MLP 汇总多视图的 VLM 三态概率，再决定是否提交。
- OpenMax（Bendale & Boult，CVPR 2016）【未核实原文，只看到检索摘要】。

差异点只剩"输入是开放词汇检测器在 155 词混淆词表上的分数向量"，方法上很薄【推】。

**新留出要求**：如果一定要做 a，必须用**新布局 v7–v9，并换成非 TVCabinet_01 的强易混资产**，否则存在资产级泄漏。但 G3.9 C 已经说明，同场景里其他柜类骗不过 V0，可用的强易混资产很难找到。**不建议做。**

### 3.2 b 几何–语义一致性（AABB 尺寸先验）——不成立，且与"桌下镂空"区别不大

**数据**：G3.4 B 中 243 个有 LiDAR AABB 的选中事件，去重后 121 个，来自 `events.csv` 的 `lidar_aabb_odom` 和 `lidar_corners_world`（世界系，地面 z=0）。

各类目标的 AABB 统计如下，格式为中位数 [最小, 最大]：

| 查询/组/实例 | n | 长边 m | 高度 m | 顶高 m | 最低点 m |
|---|---|---|---|---|---|
| table/易混/TVCabinet_01_001 | 23 | 0.25 [0.21, 1.75] | 0.33 | 0.41 [0.40, 0.49] | 0.08 |
| table/真/coffeetable | 5 | 0.69 | 0.21 | 0.33 | 0.11 |
| table/真/balconytable | 17 | 0.38 | 0.14 | 0.29 | 0.14 |
| table/真/readingdesk | 4 | 0.36 | 0.24 | 0.37 | 0.14 |
| table/真/kitchentable | 11 | 0.38 | 0.29 | 0.51 | 0.21 |
| chair/真/chaird_01_002 | 52 | 0.39 | 0.18 | 0.43 | 0.26 |
| chair/易混/NightStand_01_002 | 5 | 0.08 | 0.17 | 0.47 | 0.27 |

GT 视觉包围盒（G3.9 C `plans/c*_views.jsonl` 的 `aabb`）作为对照：

- CoffeeTable 为 1.32×0.67×0.32 m，KitchenTable 为 1.8×0.71×0.80 m，ChairD 高 0.78 m，ChairA 高 0.91 m。
- 三个长椅长 0.93–1.14 m、高 0.42–0.87 m；TVStand 为 1.6×0.44×0.45 m。

**真桌对电视柜的单特征 AUC**（去重后：真桌 28 个、电视柜 7 个；AUC>0.5 表示真桌的值更大）：

| 特征 | 长边 | 短边 | 高度 | 顶高 | 面积 | 最低点离地 |
|---|---|---|---|---|---|---|
| AUC | 0.23 | 0.17 | 0.15 | 0.22 | 0.19 | **0.77** |

**解读**：

1. LiDAR 实例 AABB 是 `lift` 中框内点 DBSCAN 后的局部簇（`detector.py` L40–78），再按点数加权平均（`instance_map.py` L37–40）。它量不出物体的真实尺寸：电视柜长边中位数 0.25 m；椅子顶高中位数 0.43 m，而 GT 为 0.78 m。
2. 尺寸先验要求的"桌面高 0.4–0.8 m、长 ≥0.5 m"，电视柜都能满足：顶高 0.41 m 落在真桌 0.29–0.51 m 之间。
3. 唯一有区分力的是"AABB 最低点离地"：电视柜 0.08 m，真桌 0.11–0.21 m。它反映的是"贴地处有没有点"，也就是"下面是不是空的"。**这与用户否决的"桌下镂空"本质相同**，只是换成了统计量。何况 CoffeeTable 在低视角下看起来是实心箱体，这正是当初否决的理由（决策记录"已放弃"一节）。
4. 长椅对椅子在 GT 尺寸上可分（长 0.93–1.14 m 对 0.44–0.68 m）。但开发集里长椅只出现在独立相机采集的 C 段，**没有 LiDAR AABB**。电视柜的例子已经说明，细长物体的长边会被严重低估，所以这一点无法用开发数据检验【推】。

**先前工作【核】**：

- OpenSight（ECCV 2024，[arXiv 2312.08876](https://arxiv.org/abs/2312.08876)）用 LLM 给出的尺寸先验筛选 2D→3D 的伪框。摘要页由子代理核读；"LLM size priors"的正文表述来自 [ECVA PDF](https://www.ecva.net/papers/eccv_2024/papers_ECCV/papers/11118.pdf)，由子代理核读，我没有复核。
- OVM3D-Det（[arXiv 2411.15657](https://arxiv.org/abs/2411.15657)）用 LLM 先验修正伪 3D 框。

两者都是离线造训练标签，没有用作导航提交门控。差异真实，但本项目数据不支持【推】。

**结论**：不建议做。如果用户仍考虑这个方向，必须明确：在本系统里，能起作用的几何量就是"桌下镂空"的变形。

### 3.3 c 历史帧回溯验证——离线可行，有得有失

**方法（离线实现于 `/tmp/dogres2/hist.py`、`hist_v2.py`）**：

1. 对 G3.6 和 G3.8 original 的每个验证请求（含 static 和 near），取请求的 AABB（odom 系）。在第一帧原地验证帧之前 1 s 以前的全部已记录帧中，用重建的位姿投影 AABB。要求投影中心落在图内、物体在相机前方，并且有同类 V0 框包含投影中心（与在线规则相同，V0 检测来自 `frames.jsonl`）。
2. 在满足条件的历史帧中，取相机距离 ≥2.5 m 的帧，按相机位置做最远点采样，选 6 张，再离线跑 V2 做 P0 帧判定。不足 6 张时按 ≥2/3 帧 ACCEPT 判定，少于 3 张视为不可用。
3. 由于需要按真值核对标签，这里只统计有 `verify.jsonl` 记录的请求，共 180 个。

**历史帧的数量与多样性**：

| 查询/组 | 请求数 | 选中前同类 V0 命中帧中位数（10% 分位） | ≥20° 不同方位数中位数 | 相机位置跨度中位数 | 历史时长中位数 |
|---|---|---|---|---|---|
| chair/真目标 | 64 | 93 (30) | 1 | 2.05 m | 50 s |
| table/真目标 | 48 | 37 (14) | 1 | 2.76 m | 53 s |
| table/TVCabinet | 30 | 122 (71) | 2 | 2.49 m | 76 s |
| table/other | 22 | 30 (6) | 1 | 2.98 m | 57 s |
| chair/other | 16 | 14 (5) | 1 | 0.58 m | 10 s |

**判定结果（请求级 ACCEPT 数/请求数）**：

| 臂 | 组 | 原地（归档） | 历史替代原地 | 原地∧历史 |
|---|---|---|---|---|
| static | chair 真目标 | 29/42 | 28/42 | 26/42 |
| static | table 真目标 | **10/33** | **3/33** | 2/33 |
| static | TVCabinet | 1/18 | **0/18** | 0/18 |
| static | table other | 10/13 | 7/13 | 7/13 |
| near | chair 真目标 | 17/22 | 14/22 | 13/22 |
| near | table 真目标 | 1/15 | 7/15 | 1/15 |
| near | TVCabinet | 2/12 | 0/12 | 0/12 |

- 电视柜历史帧的 margin 大多在 −0.45 到 −0.70 之间，相机距离 2.6–5.7 m。这与 G2e、G2h、G3.4 的"远距离验证可靠"一致。
- 桌类真目标的下降集中在 static 臂（10→3）。逐实例看：balcony 5→2，kitchen 5→2；coffee 0→4 有所改善。

**与先前工作的关系【核】**：

- **CLOSER**（[arXiv 2610.28476](https://arxiv.org/abs/2610.28476)，2026-10，本地 HTML 副本已复核）：
  - "A candidate event begins with the detection of a candidate"，在事件内跟踪候选；"The evidence cache retains views selected by a CLIP-based diversity gate"；
  - 每个视图由 LoRA 微调的 Qwen2.5-VL-7B 输出 target / non-target / uncertain，再由 MLP 融合；
  - 判定为 uncertain 时，用扩散策略主动靠近；
  - 在 Unitree Go2 上做了实机演示（Fig. 5）；
  - 单视图耗时 0.28 s、显存 17.2 GB（A100）。
- ZONDA（观测缓冲 + VLM）、DRIVE-Nav（代表视图 + 跨帧验证）见第一轮。
- OpenMask3D（[2306.13631](https://arxiv.org/abs/2306.13631)）、MaskClustering（[2401.07745](https://arxiv.org/abs/2401.07745)）、ConceptGraphs（[2309.16650](https://arxiv.org/abs/2309.16650)）是离线建图时的多视图融合，不是提交时的验证。

**差异是否真实【推】**：

与 CLOSER 相比，剩下的差异是：

- 本方法不训练，验证器是大词表检测器的 margin；
- 视图由 LiDAR 实例图和位姿几何检索，而不是 2D 跟踪加 CLIP 多样性门；
- 选中候选后完全不停车、不转身；
- 显存小于 8 GB。

单独作为主创新，会被看作"CLOSER 的检测器版本"。本项目数据还显示，"多视角"实际只是"多距离"（≥20° 的方位中位数只有 1 个）。

**可行性**：

- 离线完全可行，已经完成。
- 在线实现：检测器每帧已写 RGB（`detector.py` L206–213）；task_manager 侧的位姿来自 TF。还需要一个按实例 ID 记录历史帧的环形缓冲。
- 每个请求的额外开销为 6 次 V2 推理，约 6×15 ms，可以省掉原地验证的转身和 1 s 稳定时间。开发集 static 的验证耗时中位数为 2.8 仿真秒，见 `verifications.csv` 的 `duration_sim_sec`。

### 3.4 d 不确定带 VLM 二次确认——未实测

**开发集上的带内覆盖**（s 为 6 帧 margin 第 4 大值，NO_MATCH 记 −1；带为 [−0.3, 0.1)）：

| 组 | 视点数 | P0 ACCEPT | 落在带内 | P0 ACCEPT 且在带内 |
|---|---|---|---|---|
| chair 真目标（C / 原场景） | 308 / 151 | 242 / 79 | 47 / 49 | 25 / 30 |
| table 真目标（C / 原场景） | 177 / 84 | 26 / 32 | 41 / 29 | 8 / 18 |
| TVCabinet | 44 | 3 | 5 | **3** |
| 长椅 | 46 | 3 | 3 | 1 |
| 其他（chair/table） | 37 / 32 | 6 / 18 | 10 / 7 | 5 / 3 |
| 合计 | 978 | — | **191（19.5%）** | — |

- **全部 3 个电视柜 P0 错接受都落在带内**，这是 d 的主要依据。
- 3 个长椅错接受中有 2 个的 s≥0.1，属于"自信地错"，级联救不回来。
- 带的宽度 [−0.3, 0.1) 是本文在开发集上看过分布后取的。用于正式检验时，必须先冻结，再在新留出上报告。

**资源与延迟**：

- 闭环中 GPU 显存峰值约 4.4 GB，中位数约 4.0–4.4 GB（【核】G3.8 original static 回合 `record_dir/timing.jsonl` 的 `gpu.memory_mib`，两条回合），可用余量约 3.5 GB。
- Qwen2.5-VL-3B 的理论最低显存：BF16 5.75 GB，INT8 2.87 GB，INT4 1.44 GB；官方注明实际"at least 1.2 times higher"（【核】[QwenLM/Qwen2.5-VL README](https://github.com/QwenLM/Qwen2.5-VL) 中被 HTML 注释掉的表格，本地副本 L197–206）。
- SmolVLM 论文给出：SmolVLM-256M、500M、2.2B 单图推理分别约 0.8、1.2、4.9 GB；Qwen2-VL-2B 约 13.7 GB；InternVL2-2B 约 10.5 GB（【核】[arXiv 2504.05299](https://arxiv.org/abs/2504.05299) HTML 正文）。
- 因此可行的组合是：Qwen2.5-VL-3B 的 INT4/INT8，或 SmolVLM-500M/2.2B。
- RTX 5070 Laptop 上的延迟**未实测**。Jetson 上 Qwen2.5-VL-3B Q4 单次约 4 s 量级、学位论文报告 10 s 的数字都只来自检索摘要【未核实】。【推】估计 RTX 5070 上 3B INT4 单图加一个是非问句约 0.3–1.5 s。按 19.5% 的触发率，每次验证平均增加的墙钟时间不到 0.3 s；仿真 RTF 约 0.45 时，折合的仿真时间更少。
- 本机 `transformers` 为 4.46.3（`/home/yk/ws/.venv_ovd`），可以直接加载 Qwen2-VL；Qwen2.5-VL 需要更高版本【未核实具体版本号】。Hugging Face 在本机不可达（`curl` 20 s 超时），可能需要配置代理。

**先前工作【核】**：

- CLOSER 对每个候选事件都调用 VLM，理由是检测器"confidently wrong"。7B 加 LoRA 需要 17.2 GB。
- TriHelper（Qwen-VL 逐目标复核）、RTNav（Qwen3.5-9B，p_yes>0.90）、BeliefMapNav（GPT-4o）见旧调研。
- Fast–Slow ReAct（2608.09816）有"快慢升级"的结构【只核摘要】。
- 子代理没有找到"由检测器 margin 不确定带触发 VLM"的导航工作。

**差异【推】**：触发条件来自大词表检测器的 margin，VLM 只看约 20% 的验证，并且整套方案放得进 8 GB。差异真实但窄。审稿人会要求与"每次都调 VLM"作对照，这需要多一个臂。

### 3.5 e 异构第二意见：CLIP 裁剪分类（d 的本地替身）

**方法（`/tmp/dogres2/clip_test.py`、`clip_eval.py`）**：

- 模型为本机缓存的 `/home/yk/ws/.cache/clip/ViT-B-32.pt`。
- 输入为 V0 候选框各边外扩 15% 后的裁剪图。提示词为 `a photo of a {155 词各标签的首短语}.`，取 softmax。
- 帧分数 = P0 查询组的最大概率 − 其他标签的最大概率。
- 帧阈值 tc ∈ {−0.2, −0.1, 0}，视点按 ≥4/6 帧判定。
- 级联：带内 [−0.3, 0.1) 用 CLIP 的判定替代 P0，带外保持 P0。
- 单个裁剪的耗时中位数 43 ms，测量时 CPU 被并行任务占满，只作上限参考。

**结果**（tc=−0.1；"级联"为带内由 CLIP 判定；"只否决"为带内仅能把 P0 的 ACCEPT 改成拒绝；"只救回"为带内仅能把 P0 的拒绝改成 ACCEPT）：

| 组 | P0 | 级联 | 只否决 | 只救回 |
|---|---|---|---|---|
| TVCabinet | 3/44 | **1/44** | 0/44 | 4/44 |
| 长椅 | 3/46 | 3/46 | 2/46 | 4/46 |
| chair 真目标（C） | 242/308 | 238/308 | — | — |
| chair 真目标（原场景） | 79/151 | **58/151** | — | — |
| chair 真目标合计 | 321/459 | 296/459 | 278/459 | 339/459 |
| table 真目标（C） | 26/177 | **50/177** | — | — |
| table 真目标（原场景） | 32/84 | 31/84 | — | — |
| table 真目标合计 | 58/261 | 81/261 | 52/261 | 87/261 |

**解读**：

- 合计看，级联在桌类上收益明显。但这部分收益全部来自 C 段的独立相机 PNG。在原场景（G3.4 B 和闭环 JPEG）上，桌类持平，椅子掉了 21 个视点。
- 只否决能把电视柜压到 0，但椅子真目标损失 43 个视点。只救回则让电视柜和长椅各多接受 1 个。后者正是 C1 在第三次留出上失败的模式：开发集上接受率上升，留出集上错接受随之上升。
- 【推】CLIP ViT-B/32 对"低视角、局部截断的家具裁剪"判别力不够。如果做 d，真正的问题是更强的 VLM 能否在带内同时满足"压住易混"和"不伤椅子"。这可以离线回答（第 4.2 节）。

**先前工作【核】**：

- DetPO（[ggare-cmu/DetPO](https://github.com/ggare-cmu/DetPO) README）提供 `--siglip_rescore` 和 `--vqa_rescore` 两种重打分，并用"contrastive error examples"细化类描述。
- VLFM 有 BLIP-2 逐框 VQA 的可选项（旧调研）。
- "Fantastic Tractor-Dogs…"（ICLR 2026，OpenReview）指出开放词汇检测器在缺席类上会给出自信的误检【未核实正文，只看到检索摘要】。

---

## 4. 排序与推荐

| 排名 | 候选 | 方法新颖度【推】 | 开发集离线证据 | 时间风险 | 结论 |
|---|---|---|---|---|---|
| 1 | **c′ 转身失败时用历史帧兜底**（c 的窄化） | 中低：与 CLOSER 相近，差异在于不训练、位姿索引、不停车 | 历史帧可用率约 95%–100%；电视柜在历史帧上 0/30 被接受；替代原地时 static 桌真目标从 10 降到 3，所以只作兜底 | 中 | **首选（勉强）** |
| 2 | **d 不确定带本地 VLM 复核** | 中低：差异在 margin 触发和 8 GB 预算 | 带内含全部 3 个电视柜错接受；CLIP 替身在原场景为负；VLM 未实测 | 中，取决于能否下载 | **备选**，先过离线门槛 |
| 3 | e CLIP/SigLIP 第二意见 | 低 | 原场景为负 | 低 | 不推荐单列，可作 d 的消融 |
| 4 | a 学习式门控 | 低（MetaDetect 同构） | 留一实例失败；有效时存在资产泄漏 | 高 | 不做 |
| 5 | b 尺寸先验 | 中（ObjectNav 中未见） | 不可分；能分的信号是镂空 | 高 | 不做，且触碰否决方向 |

### 4.1 首选：c′ 历史帧兜底验证（"no-stop fallback verification"）

**机制**：

- 主判定仍是 P0 原地验证，规则不变。
- 只有当原地验证以 `spin_aborted` 结束时（G3.8 第二次留出中 static 臂 81 次，决策记录 G3.8 节），才改用该实例的历史帧判定，不再进入冷却和重试。历史帧取 ≥2.5 m、按位置最远点采样 6 张，P0 帧规则，≥4/6 通过。
- 历史帧不足 3 张时，按原逻辑处理（冷却）。

**为什么只做兜底**：开发集上，历史帧替代原地验证会让 static 桌真目标从 10/33 降到 3/33。只在原地验证本来就判不出来的情况下使用，正常判定一项不动，也就不会出现 C1 那种"正常路径上接受率漂移"的风险。

**能写的贡献句**：

> "When the in-place check cannot be executed (in-place rotation aborted), the verifier falls back to pose-indexed past keyframes of the same LiDAR instance; this removes the stop-and-turn dependency without changing the primary gate."

数字要在新留出上给出。

**最小实验**：

1. 离线（约 0.5 天）：用开发集 static 的 48 次 `spin_aborted` 估计兜底能给出多少判定，以及其中真目标和易混物各占多少。
   - 其中 37 次能在同一回合找到同一实例后来的 `verify.jsonl` AABB（G3.6 有 16/23，G3.8 有 21/25）。
   - 另外需要从 task_manager 日志的 `verification_decision` 事件中取时间戳。
2. 在线实现（约 1 天）：detector 侧按实例维护历史帧和位姿缓冲；task_manager 在 `spin_aborted` 时发出"历史验证"请求。**建议同时把每次验证请求的 AABB、请求时间和历史帧 ID 写进 `verify.jsonl`**，方便日后逐条复核。
3. 闭环：v4–v6 换新种子（例如 97/107/117，避开 7–87），static-P0 与 static-P0+兜底配对，72 回合，约 9 小时（按 G3.8 的 168 回合约 21 小时折算）。如需与 none 配对，再加 36 回合，约 4.5 小时。

**新留出的选择**：c′ 不训练，只有 3 个超参数（2.5 m、6 张、≥4/6），都沿用已有规则或在开发集上选定。因此可以用 **v4–v6 的新种子**，不必建新布局。理由：易混资产与开发集相同，这一点 P0 本身也一样，不是 c′ 特有的泄漏；种子不同，轨迹和发现位姿就不同。如果要回应"布局已看过"的质疑，再加一个新布局 v7 更好，但会多出 G3.5 式的建图和预检，约 1–2 天。

**主要审稿风险**：

- 与 CLOSER 的距离近。
- 本质上是补救基础设施问题（Nav2 足迹 TF 时效），容易被看成工程修补而非方法。
- 增益依赖转身中止的频率。如果审稿人要求先修好 TF，增益就会消失。
- 历史帧方位多样性低，不能宣称"多视角"。

### 4.2 备选：d 不确定带本地 VLM 复核

**离线 go/no-go 检查（先做这一步，不做就不进闭环）**：

1. 把 Qwen2.5-VL-3B（INT4/INT8）或 SmolVLM 下载到本机。需要先解决 Hugging Face 访问问题。
2. 冻结提示词：裁剪图加原图，问"Is the object in the box a {query}? Answer yes or no."。冻结带宽 [−0.3, 0.1)。
3. 在开发集的 191 个带内视点上离线运行，报告"级联"相对 P0 的变化，**按来源（C 与原场景）分开**。重点看原场景：电视柜 3/44 能否降下来，同时椅子真目标 79/151 和桌真目标 32/84 不下降。
4. 同时记录单图延迟和显存（与 YOLO-World 双模型同卡）。

**能写的贡献句**：

> "A margin-triggered cascade: a large-vocabulary detector decides confidently separated cases, and a local VLM is consulted only in the uncertain band (≈20% of verifications), keeping the full stack within an 8 GB laptop GPU."

**最小实验**：离线检查不到 1 天（含下载和安装）。通过后，闭环为 v4–v6 新种子，static-P0 与 static-P0+VLM 共 72 回合，约 9 小时。如果审稿人要求"每次都调 VLM"的对照，再加 36 回合。新留出的理由与 4.1 相同：可以用 v4–v6 新种子，因为 VLM 不在 TVCabinet 上训练。

**主要审稿风险**：

- 这是拥挤方向：CLOSER、TriHelper、RTNav、BeliefMapNav 都用 VLM 复核。
- 带宽是看过开发集分布后定的。
- 3B 量级的 VLM 在低视角、截断的家具裁剪上未必比 CLIP 强。
- 只有 2 个查询类别。

### 4.3 如果两项都不做

保持 P0 作为最终方法，把本轮结果作为论文的分析段落或补充材料：

1. 学习式门控在留一实例下失败（35/44），说明"手工的同级 / 非目标分组"比"从数据学"更能外推到没见过的易混实例。
2. 几何尺寸不能区分，能区分的只有镂空。
3. 历史帧多为"多距离"而非"多视角"。

这些都只用开发集，不涉及泄漏。

**对一月截止的风险**：两个推荐项各需约 1–2 天开发，外加 9–14 小时闭环机时，与"12 月中旬起写作"兼容。但本轮离线证据都偏弱，**投入闭环之前应先过各自的离线检查**。

---

## 5. 局限与未核实项

- **开发集的强易混物只有一个实例**（TVCabinet_01_001），它在 G3.4 B 和闭环 original 里出现的视点高度相关。本文所有关于"易混物"的数字，都应理解为"这一件电视柜在若干方向上的表现"。
- 标签：闭环 original 的 other 组含串框噪声（G3.2）。G3.4 B 的 confuser 是按最近 GT 自动标注的，没有截图核实。G3.9 C 的标签经过截图核实。
- 闭环帧只存了 JPEG q85，离线重跑与在线结果的帧级一致率为 89%，视点级为 93%。c 和 e 中涉及闭环帧的数字都带有这一误差。
- a 的阈值是在测试折上选的，偏乐观；即便如此，留一实例下仍然失败，结论不受影响。
- c 只覆盖有 `verify.jsonl` 记录的请求。`spin_aborted` 本身没有 AABB 记录，c′ 的兜底效果尚未离线估计，需按第 4.1 节步骤 1 补做。
- d：本机没有 VLM 权重，Hugging Face 不可达，所以**没有任何 VLM 的实测**。延迟数字是推断，Jetson 上的数字【未核实】。Qwen2.5-VL 所需的 `transformers` 版本【未核实】。
- e 的 CLIP 耗时（43 ms）是在 CPU 被并行任务占满时测的。
- 文献：
  - CLOSER、MetaDetect、Contextual Rescoring、OVM3D-Det、QuantiPhy、OpenMask3D、MaskClustering、ConceptGraphs、SmolVLM 的 arXiv 摘要或 HTML 页面有本地副本，已核。
  - Qwen2.5-VL 的显存表来自官方 README，已核。
  - OpenSight 只核了摘要页，正文中的尺寸先验表述由子代理读 ECVA PDF 得到。
  - OpenMax、"Fantastic Tractor-Dogs"、EviNav、WildDet3D-Data、Jetson 延迟数字只看到检索摘要【未核实】。
  - Hugging Face 模型卡无法下载，模型卡中的显存数字均【未核实】。
- 副作用：第一次在 `.venv_ovd` 中 import ultralytics 时，在 `~/.config/Ultralytics/settings.json` 生成了一个默认设置文件。之后的运行都把 `YOLO_CONFIG_DIR` 设到了 `/tmp/dogres2`。

## 6. 复现

所有脚本和中间结果都在 `/tmp/dogres2/`。依次运行：

| 步骤 | 命令 | 输出 |
|---|---|---|
| 构造开发集 | `python3 build.py` | `frames.json` |
| V2 稠密分数 | `/home/yk/ws/.venv_ovd/bin/python dense.py` | `dense.json` |
| a 的评估 | `python3 gate2.py` | 打印结果 |
| c 的位姿与历史帧 | `python3 hist.py` | `hist.json` |
| c 的 V2 重跑与 JPEG 对照 | `.venv_ovd` 运行 `hist_v2.py` | `hist_v2.json` |
| e 的 CLIP 打分 | `.venv_ovd` 运行 `clip_test.py` | `clip.json` |
| d、e 的带内与级联统计 | `python3 clip_eval.py` | 打印结果 |

b 的 AUC 由内联脚本直接读取 `20261115_G3.4_发现位姿受控对比/events.csv` 计算。

## 参考文献

1. （作者未核）CLOSER: Evidence-Aware Active Visual Verification for Embodied Object-Goal Navigation, arXiv 2026. https://arxiv.org/abs/2610.28476 ；HTML https://arxiv.org/html/2610.28476v1
2. Schubert et al., MetaDetect: Uncertainty Quantification and Prediction Quality Estimates for Object Detection, 2020. https://arxiv.org/abs/2010.01695
3. Pato et al., Seeing without Looking: Contextual Rescoring of Object Detections for AP Maximization, CVPR 2020. https://arxiv.org/abs/1912.12290
4. Bendale & Boult, Towards Open Set Deep Networks, CVPR 2016.【未核实原文】
5. Zhang et al., OpenSight, ECCV 2024. https://arxiv.org/abs/2312.08876 ；https://www.ecva.net/papers/eccv_2024/papers_ECCV/papers/11118.pdf
6. Huang et al., OVM3D-Det, 2024. https://arxiv.org/abs/2411.15657
7. QuantiPhy, 2025. https://arxiv.org/abs/2512.19526
8. Takmaz et al., OpenMask3D, 2023. https://arxiv.org/abs/2306.13631
9. Yan et al., MaskClustering, 2024. https://arxiv.org/abs/2401.07745
10. Gu et al., ConceptGraphs, 2023. https://arxiv.org/abs/2309.16650
11. Marafioti et al., SmolVLM, 2025. https://arxiv.org/abs/2504.05299
12. Qwen2.5-VL 官方仓库 README（显存表）. https://github.com/QwenLM/Qwen2.5-VL
13. DetPO 官方仓库 README. https://github.com/ggare-cmu/DetPO
14. StopWatch: Goal Grounding for Object-goal Navigation, 2026. https://arxiv.org/abs/2610.23841
15. Hierarchical Aggregation of Semantic Uncertainty in 3D Scene Graphs, 2026. https://arxiv.org/abs/2609.22351
16. 第一轮与旧调研中已核的工作：TriHelper、RTNav、BeliefMapNav、ZONDA、DRIVE-Nav、Fast–Slow ReAct、AECNav、ApexNav、VLFM，见 [DOG_METHOD_INNOVATION_OPTIONS_20261119.md](DOG_METHOD_INNOVATION_OPTIONS_20261119.md) 和 [DOG_INNOVATION_SUFFICIENCY_RESEARCH_20261113.md](DOG_INNOVATION_SUFFICIENCY_RESEARCH_20261113.md)。
17. 本项目：[决策记录](DOG_MAIN_INNOVATION_DECISION_20261113.md)；`semantic_mapping/runtime/ovn/verification.py`、`detector.py`、`instance_map.py`、`task_manager.py`；批次 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/` 下的 G3.4 B、G3.6、G3.8（original）、G3.9 C，以及 G3.5 的 `placements.csv`（只读资产名）。
