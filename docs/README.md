# 文档导航与精简建议

**2026 年 11 月论文写作入口：**[低机位四足目标导航与原地复核](paper/README.md)。当前方案、主要实验结果、文献和便携数据均从这里查找。

目录审核：2026-10-26。覆盖本目录全部文件的归属、用途与本地链接；不是重新验收代码、实验或外部文献。保留既有正文，仅修正两处改名后的报告链接。

**当前研究阅读顺序：**[融合规则](FUSION_EVIDENCE_BUDGET.md) → [10 月 26 日细化审查](research/SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md) → 按需读[方法草稿](research/QUALITY_AWARE_BOUNDED_EVIDENCE_METHODS_20261024.md)或 [ScanNet++ 小样本方案](research/SCANNETPP_FUSION_FEASIBILITY_20261026.md)。运行时查 [RUNBOOK](RUNBOOK.md)，实机查 [Lite3 交接](LITE3_REAL_HANDOFF.md)。

**10 月 28 日研究补充：**先验匹配与采信排序对照完成后，下一步方法选择见[融合改进方案](research/SEMANTIC_FUSION_IMPROVEMENT_PLAN_20261028.md)及[语义建图一手方法附录](research/SEMANTIC_FUSION_PRIMARY_METHODS_20261028.md)。两份为候选设计与数据可行性核对，尚无新算法效果；下方文件数量、大小保留 10 月 26 日目录审核口径。

阅读时区分三件事：代码已经实现什么、实验实际证明什么、下一步建议做什么。日期化研究稿与实验快照不自动变成当前操作规范。

## 目录总体情况

新增本索引前共 54 个文件、约 13.64 MiB。大小按文件逻辑字节统计，KiB=1024 字节。

| 部分 | 文件数 | 约大小 | 职责与判断 |
|---|---:|---:|---|
| 顶层现行/专题说明 | 9 | 157 KiB | 状态、运行、算法与专项流程；部分内容过长、职责重叠，优先精简。 |
| `research/` | 8 | 149 KiB | 调研、方法草稿和候选设计；按日期保留，不能全部当成待执行任务。 |
| `results/` | 31 | 1.67 MiB | 五批历史结果、表格、图像和当时配置；保留证据，避免为减少文件数而删。 |
| `agents/` | 3 | 1.7 KiB | 协作约定，通常不需要用户阅读。 |
| `WORKSPACE_*` | 3 | 11.66 MiB | 本机历史审核和两种格式的同一清单，已被 Git 忽略，不随仓库上传。 |

文档占用空间很小。真正需要处理的是重复叙述、过期的“当前”描述及跨系统无法打开的本机证据链接。

## 顶层九份说明

| 文件 | 约 KiB | 内容 | 建议职责与精简点 |
|---|---:|---|---|
| [PROJECT_STATUS.md](PROJECT_STATUS.md) | 7.1 | 当前能力、最新有效证据、待办及数据留存边界。 | 已于 10 月 26 日压缩为 66 行，移除修改流水并补齐 24–26 日进展；以后只更新状态和证据入口。 |
| [RUNBOOK.md](RUNBOOK.md) | 36.1 | 通用准备、Gazebo 室内/室外启动、自动六方法采集、自然/手动恢复测试、经典融合比较、查询导航、M2DGR、CLIP、Lite3 采集与复现。 | 786 行，流程多但各有用途；保留命令的唯一入口，压缩开头修复历史。页首 10 月 7 日早于新增的 24/25 日流程。 |
| [FUSION_EVIDENCE_BUDGET.md](FUSION_EVIDENCE_BUDGET.md) | 33.5 | 点支持与质量预算、时间支持、源图去重、静态记忆、验证边界，以及机制/参考/纠错/六方法评测命令和历次结果。 | 473 行，混合“算法、操作、结果”最明显。保留公式、接口与边界；命令归 RUNBOOK，历次数字指向结果。页首 10 月 7 日未反映后续追加。 |
| [INDOOR_GAZEBO_BENCHMARK.md](INDOOR_GAZEBO_BENCHMARK.md) | 13.8 | Indoor-7 类别、场景资产、共享架构、模型能力、评价与验收范围。 | 保留为室内实验定义；历史结果表与下一步安排不宜再复制状态页。它主要面向查询导航，不是全部融合离线研究的总计划。 |
| [LITE3_REAL_HANDOFF.md](LITE3_REAL_HANDOFF.md) | 12.3 | 实机已有证据、保留输入、代码入口、下一次连接流程及运动前阻塞项。 | 独立保留；与 RUNBOOK 的终端操作有重叠，交接页可只留状态、门禁与链接。 |
| [STATIC_CONFIRMATION.md](STATIC_CONFIRMATION.md) | 6.1 | 目标发布前的候选年龄、有效支持、预算复查及四臂比较约定。 | 保留。研究的是查询决策层，与体素融合预算不是一项工作。 |
| [CARLA_IMAGE_BENCHMARK.md](CARLA_IMAGE_BENCHMARK.md) | 9.8 | 共享图像采集、CLIP/SegFormer 二维识别比较和指标。 | 保留作可选后端评测；当前融合研究可暂不读。 |
| [CARLA_RELIABILITY_BENCHMARK.md](CARLA_RELIABILITY_BENCHMARK.md) | 21.5 | 三维投影可靠性、时间偏移、真值对齐、因子统计及体素消融。 | 比二维文档详细有必要；二者不是重复测试。历史结果不能当现版复跑。 |
| [SEGFORMER_EBIKE_FINETUNE.md](SEGFORMER_EBIKE_FINETUNE.md) | 4.6 | 电动自行车数据集、微调、验证和模型接入。 | 户外专项，按需保留；文档存在不表示已训练出合格模型。 |

## research：八份文件分别解决什么

| 文件 | 约 KiB | 用途与时效 |
|---|---:|---|
| [QUALITY_AWARE_BOUNDED_EVIDENCE_METHODS_20261024.md](research/QUALITY_AWARE_BOUNDED_EVIDENCE_METHODS_20261024.md) | 40.2 | 创新点一的方法/实验写作草稿，含中文正文、英文方法、审查问题、术语和参数。篇幅偏大；中英文是两种写作产物，审查及旧计划可缩成链接。文内“尚无修复后新采集”是写作时的状态，后续已有 24 日三条不同流程记录，仍不等于完成原定六条匹配重复。 |
| [SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md](research/SEMANTIC_FUSION_REFINEMENT_REVIEW_20261026.md) | 35.9 | 最新三条记录的类别/概率诊断、失败体素解释、质量排序问题、文献和候选细化。当前判断方法改进时优先读；候选尚未实现。保留独有诊断与来源，后续可压缩与方法稿重复的背景。 |
| [SCANNETPP_FUSION_FEASIBILITY_20261026.md](research/SCANNETPP_FUSION_FEASIBILITY_20261026.md) | 16.0 | 一至两个真实室内场景的最小数据清单、RGB-D/位姿接入、标签与评分方案。独立保留；尚未下载、接入或产生实验结果，不是已经完成的新数据集验证。 |
| [LITE3_CAMERA_VIEW_AND_POSTURE_20261011.md](research/LITE3_CAMERA_VIEW_AND_POSTURE_20261011.md) | 13.3 | 原厂相机下俯、机身姿态、内外参与可见性关系，核查可用控制接口。实机视野问题的专项依据。 |
| [LITE3_HOST_COMPUTE_FEASIBILITY_20260922.md](research/LITE3_HOST_COMPUTE_FEASIBILITY_20260922.md) | 6.8 | 上位机/机载分工和计算配置可行性。历史选型依据，不是当前性能保证。 |
| [LITE3_OPEN_SOURCE_LIVOX_CPU_PRACTICES_20260906.md](research/LITE3_OPEN_SOURCE_LIVOX_CPU_PRACTICES_20260906.md) | 15.7 | 驱动、FAST-LIO、录包和显示的减载实践及静止分层测试建议。保留来源，已不需把全部建议视为下一步。 |
| [LITE3_SENSOR_RATE_ACCEPTANCE_20260906.md](research/LITE3_SENSOR_RATE_ACCEPTANCE_20260906.md) | 10.7 | 平均频率、连续空档、里程计转发比例的区别与验收理由。历史原包已删，原数字不能重算；现行实机状态看交接。 |
| [LITE3_SEMANTIC_NAVIGATION_ALTERNATIVES_20260906.md](research/LITE3_SEMANTIC_NAVIGATION_ALTERNATIVES_20260906.md) | 10.5 | 低算力闭集、按需开放词汇、外置计算三种路线的权衡。候选路线未替代现行主线，保留作决策背景。 |

这八份并非八个必须同时推进的项目。当前主要是融合细化与小样本数据验证；五份 Lite3 调研按实机问题查阅即可。

## results：五批材料与文件分工

| 目录 | 所含文件的内容 | 是否重复 |
|---|---|---|
| [carla_motion_v2_20260813](results/carla_motion_v2_20260813/README.md) | `README.md` 解释结论和限制；`constant_point/`、`stationary_point/`、`turning_point/`、`turning_voxel/` 各有 `report.json`（参数、覆盖、逐类与消融统计）和 `factor_summary.csv`（因子分层表）。共 9 文件。 | 四种条件各有用途；原数据集缺失，保留摘要。旧 AURC 口径不能直接与新结果比较。 |
| [indoor_gazebo_20260915_20260918](results/indoor_gazebo_20260915_20260918/README.md) | `README.md` 索引；`performance_20260915.md` 性能基线；`chair_navigation_20260916.md` 导航与停止；`cloud_stride3_20260918.md` 发布步长复测；`analysis_summary.json` 分析数据；`phases.tsv` 阶段标记；`protocol/` 两份 YAML 保存当时导航和语义配置。共 8 文件。 | 目的不同，不是三次相同成功率实验；16/18 日原包已删。 |
| [indoor_gazebo_20261003](results/indoor_gazebo_20261003/README.md) | `README.md` 复验过程和边界；`summary.json` 全部 12 次尝试及最终配置；`trajectory.png` 成功运行轨迹。共 3 文件。 | 保留失败分母，不只留最佳运行数字。 |
| [indoor_static_confirmation_20261007](results/indoor_static_confirmation_20261007/README.md) | `README.md` 八臂结果；`summary.csv/json` 可读表与结构化记录；`comparison.png` 比较图；`query_views.png` 查询视角；`protocol/` 中的确认说明、语义 YAML、场景 manifest 为当时冻结版本。共 8 文件。 | 表/JSON/图用途不同；冻结协议与顶层现行文件同名也不能直接去重。 |
| [lite3_20260924_20260926](results/lite3_20260924_20260926/README.md) | `README.md` 索引；`chair_projection_20260924.md` 第四处低机位投影失败边界；`static_fusion_20260926.md` 静止融合、退出异常和连接排查。共 3 文件。 | 阴性结果有解释价值；不代表 10 月 11 日最新完整实机状态。 |

**当前缺口：**仓库内 `results/` 尚无 10 月 24–25 日三条采集及经典融合对比的便携摘要。新研究稿引用了 Linux 本机结果路径；到 Windows 只取仓库时，不能靠这些链接获得原结果。后续备份应优先补这部分的小型汇总、图表和协议，而不是继续增加同义研究说明或上传全部录包。

## 协作文件与本机清单

- [agents/domain.md](agents/domain.md)：领域词汇与规则入口；[issue-tracker.md](agents/issue-tracker.md)：GitHub 工单使用约定；[triage-labels.md](agents/triage-labels.md)：五种工单标签。三份很小，有独立作用。
- `WORKSPACE_AUDIT.md`：历史审核及后续实际清理记录，约 40 KiB，保留作本机追溯。
- `WORKSPACE_FILE_INVENTORY.md`（约 4.30 MiB）和 `.html`（约 7.33 MiB）：同一 9 月 29 日逐文件快照的两种展示形式，已经过时，不代表现存文件。可考虑仅留一种或两者均移除，但本次未删除。

## 建议精简顺序

1. 状态页已完成精简：只留能力、最新有效证据、当前待办；停止追加每轮测试数量和修改流水。
2. 融合规则页只留现行公式、接口与边界；操作和结果分别指向 RUNBOOK、批次结果。
3. 方法草稿保留拟用于论文的正文，审查记录和实验计划转为简短链接；不要覆盖当时的历史结论。
4. 新结果先形成一份有数据来源的便携摘要，再由状态和研究文档链接它，避免数字在多处复制。

本轮完成清理标记、导航和失效链接修复，没有删除研究/结果文档，也没有批量搬迁或重写用户正在编辑的正文。历史日期按原样保留；上述精简是后续编辑建议，不是已完成的改写。
