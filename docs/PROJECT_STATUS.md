# 项目状态

## Go2 室内 OVN

当前支持 AWS Small House 中的 `chair`、`table` 查询，并已完成 AWS Hospital（`aws_hospital`）跨场景零调参迁移验证（`chair`、`sofa` 正式闭环与 `table`、`bed` 诊断）。YOLO-World 和 RGB/LiDAR 投影生成三维实例候选，任务管理器按所选策略复核并提交接近点。FAST-LIO 提供定位，Nav2 依据 LiDAR 几何代价地图规划，速度平滑器向 `/cmd_vel_champ` 发出最终指令。

启动命令见[运行手册](RUNBOOK.md)，房间、场景变体和评分见[室内实验指南](INDOOR_GAZEBO_BENCHMARK.md)。

## 已完成的验证

完成纯 OVN 解耦时，`semantic_mapping` 构建通过，124 项功能测试通过。Small House 的 `static/P0` 启动确认了里程计、OVN 观测、代价地图和 Nav2 就绪。短转身一次完成，另一次触发碰撞保护后停稳。该轮验收覆盖启动和速度链。

### G4.2 转向与接近止损（r2，2026-11-26 已通过并冻结收口）

- **代码与构建**：第二轮综合止损方案（去盲转恢复行为树 `config/nav2_bt_no_blind_spin.xml`、探索 frontier 连通可达检查与在途阻塞取消、接近点真实欧氏距离分层与全程连通过滤、失效触发接近刷新与独立换点额度、Nav2 Spin 剩余转角补发与 25° 容差接受）已同步至主工作树并完成主工作区 `colcon build --base-paths src --symlink-install --packages-select semantic_mapping` 安装。功能单测 **152 passed**（跳过既有全库风格检查 `test_flake8.py`、`test_pep257.py`）。
- **闭环配对验证（对比 G3.8，严格同条件与 v5 接触审计）**：
  - Stage 3a(r2)（original，40/40 配对）：闭环成功 `16/40 → 23/40`（40.0% → 57.5%），正确发布 `22 → 29`，禁止接触 `3 → 0`，`Turning 1.57` `89 → 1`。
  - Stage 3b(r2)（v4–v6 第二次留出，72/72 配对）：闭环成功 `23/72 → 28/72`（31.9% → 38.9%），正确发布 `41 → 46`，无发布 `7 → 0`，`spin_aborted` `81 → 2`，`Turning 1.57` `87 → 0`；禁止接触 `1 → 3`、`static` 错发布 `4 → 11`（主要为恢复探索后暴露既有感知对强易混物误接受及 2 例 LiDAR 盲区接触、1 例窄折叠门多轮替换蹭门）。
  - **合并 3a+3b（112 回合）**：闭环成功 `39/112 → 51/112`（34.8% → 45.5%，配对 McNemar 精确检验 $+21/-9$，$p=0.0428$），正确发布 `63 → 75`，无发布 `15 → 2`，禁止接触 `4 → 3`，`Turning 1.57` `176 → 1`。
- 完整批次记录见 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261123_G4.2_转向与接近止损/README.md`，便携表格已同步至 [docs/paper/data/](paper/data/README.md)。

### M1 / M2 离线几何不确定性与跨视角融合分析（2026-11-26 已收编论文，M3 暂缓停办）

- 零参数解析截断/仰角验证（M1，7,738 + 619 视点与 148 回合闭环拉黑审计）与真实状态机口径下路线 A（硬门控）vs. 路线 B（跨视角高斯递推融合）离线对比（M2）已作为机理分析与负结果消融正式收编至 [docs/paper/RESULTS.md](paper/RESULTS.md) 与 [docs/paper/METHOD.md](paper/METHOD.md)，5 份便携 CSV 已同步至 [docs/paper/data/](paper/data/README.md)。
- 鉴于真实状态机口径下 `NO_EVIDENCE` 非感知冷却已吸收高物体近距截断、`G2_15deg` 在 `random_100` 上仅带来 `+1.59 pp` 增量且无法压低易混物错发布，不再新建 M3（`static_geo` 闭环策略臂），主工作树运行代码继续保持冻结在 G4.2(r2)。

### G4.3 医院跨场景多类闭环（`aws_hospital`，2026-11-27 已验收通过并冻结）

- **实验范围与冻结口径**：在完全冻结 G4.2(r2) 方法参数（$\tau=0.5$、$\theta=-0.10$、6 帧第 4 次序统计量、1.0 m 冷却、155 词 V2 词表与 Nav2 几何配置）的前提下，先完成医院资产加载与 DAE 朝向修复（48/48 模型相对 Gazebo 11 原生 MeshManager 偏差 $\le 1\text{e-}3\text{ m}$，Small House 104/104 目标三角形零变化，回归测试 **156 passed**）及 Stage 0–0d 准入与诊断，随后冻结正式清单 [hospital_g43_multiclass_20261126.yaml](../config/benchmark/hospital_g43_multiclass_20261126.yaml) 与两份验收合同，执行 `chair`（2 起点、22 GT）与 `sofa`（1 起点、3 GT）× 2 种子（7、17）× `none`/`static` 共 **12 回合**配对闭环（12 次尝试、0 次基础设施重试）。
- **正式闭环结果（12/12 终态，12/12 v5 接触审计覆盖，0 禁止接触）**：
  - `chair`（4 对）：`none` **4/4** 成功、`static` **4/4** 成功（均精准命中 `PotatoChipChair_8/16`，3D 表面距 0.027–0.043 m，0 错发布），`static` 验证额外耗时仅 **2.6–4.1 sim s**。
  - `sofa`（2 对）：`none` 0/2 成功且出现 **1/2 错发布**（seed 7 误发未注册医院病床 `CGMClassic_3`，距病床表面 0.015 m、距最近沙发 7.10 m，`outside_radius`）；`static` 0/2 成功但 **0/2 错发布**（2/2 `no_target`，压制了病床误发，同时体现跨域阈值边界的保守权衡）。
  - 全部 6 对配对 4 对双成功、2 对双失败（McNemar 精确检验 $p=1.0$），定位为 Small House 主实验之外的零调参跨场景泛化、安全性与失效边界佐证。
- **未纳入正式矩阵的两类诊断结论**：`table`（Stage 0d）在无遮挡近距对 `AdjTable_1` 两次高置信度 `ACCEPT`（$s=0.748/0.464$，`desk` IoU 0.990/0.988），但受医院狭窄办公室宽度（2.35 m vs. 桌宽 1.61 m）与冻结 Nav2 膨胀制约，前侧 `inscribed`、后侧不连通致 0 接近点；`bed`（Stage 0）存在跨场景 V0/V2 框与地面重叠失配（margin −0.26 至 −0.75）。
- 完整批次记录见 `/home/yk/ws/indoor_benchmark_runs/aws_hospital/20261126_G4.3_医院跨场景多类闭环/README.md`，3 份便携 CSV 已同步至 [docs/paper/data/](paper/data/README.md)，结论已收编至 [docs/paper/RESULTS.md](paper/RESULTS.md)。

G2–G4 的闭环实验和适用范围见[论文资料](paper/README.md)。已退役的旧速度门控、闭集测试说明与项目状态可从 Git 历史版本 `23a7c38` 查阅。原始室内实验由 `/home/yk/ws/indoor_benchmark_runs` 各批次保管，未包含在 GitHub 仓库中。
