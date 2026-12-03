# DOG · Go2 低机位开放词汇目标导航

在 ROS 2 Humble 和 Gazebo Classic 中运行 Go2 低机位室内开放词汇目标导航（OVN）。YOLO-World 检测与 RGB/LiDAR 投影生成三维实例候选，任务节点可在发出接近目标前执行原地复核。FAST-LIO 提供定位，Nav2 负责规划与控制。

论文冻结基准见发布分支 `publish/ovn-20261129`，覆盖 Small House 的 `chair`、`table` 和 G4.3 Hospital 的 `chair`、`sofa`。医院 `table`、`bed` 用于准入复测或诊断。复核方法、结果与便携数据见[论文资料](docs/paper/README.md)。

本分支扩展了 `/text_query` 的单物体查询。可发送 `chair`、`red chair`、`red wooden chair`，或 JSON `{"category":"chair","color":"red","attributes":["wooden"]}`。颜色、材质与风格各最多指定一项。跨物体空间关系如 `chair next to table` 不受支持。

[扩展词表](config/ovn_vocabulary.yaml)提供基础类和同义词。词表外的合规物体名也可作为基础类，经 `WAIT_VOCAB` → `active_query_ready` 注入当前查询的 V0/V2 词表。Static-P0 属性查询开始时经 `/ovn/active_query` 异步预加载[本地 ViT-B-16-SigLIP webli FP16 缓存](config/attribute_ovn.yaml)。`VERIFY_LOOK` 等待预加载结束，随后才启动 `VERIFY_WAIT` 的 10 仿真秒窗口。类别 Step A 通过后执行属性评分。纯类别查询不触发 SigLIP 加载，`verify_policy:=none` 会关闭整个复核流程并禁用属性查询。操作示例见[运行手册](docs/RUNBOOK.md#查询目标)。

### 已验证范围与已知限制

- Stage 2 的 26/26 原版纯类别回归用例均确认零 SigLIP 加载。
- Stage 2c 受控双椅的 6 个彩色回合均到达目标附近，`wait_timeout`、错色发布、禁止接触均为 0。冻结的 Nav2 `PositionGoalChecker` 不约束终末朝向，独立严格验收通过 1/6，其余回合同实例视线检查未通过。
- Stage 2d 在原版 Small House 实测了词表注入与静态复核链路。扩展类在冻结 V2 检测置信度 `conf=0.25` 下未通过静态验收门，计划中的正式导航回合完成 0/4。
- 低光照下的黑、白、灰存在颜色歧义。材质和风格已覆盖解析、在线评分与单测，严格的属性 benchmark 验收目前仅覆盖颜色。
- `raw_bbox` 可在已同步的 RGB+LiDAR 帧内处理目标点云稀疏、投影覆盖不足或 3D lift 失败，传感器同步门控沿用基线。在线任务判定读取 TaskManager 的 `verification_decision`，通过 `query_id` 和 `request_id` 对应感知侧 `verify.jsonl` 原始复核记录。

## 启动 Small House

在工作区终端构建：

```bash
cd /home/yk/ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --packages-select semantic_mapping
source install/setup.bash
```

终端 1 启动 OVN 原地复核。前提是工作区已有 Go2 仿真、FAST-LIO、Nav2、本地 OVN 权重和可用的 CUDA 推理环境。用 `Ctrl+C` 停止本次启动。

```bash
ros2 launch semantic_mapping semantic_sim.launch.py \
  ontology_profile:=indoor7 world:=aws_small_house query_backend:=ovn \
  verify_policy:=static verification_partition:=P0 \
  navigation_enabled:=true gui:=false rviz:=false
```

导航就绪后，从终端 2 发送一次目标查询：

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
ros2 topic pub --once /text_query std_msgs/msg/String '{data: chair}'
```

`/query_target_pose` 表示估计的目标位置，`/goal_pose` 表示接近点。查询消息送达后，仍需用 Nav2 的执行结果和独立验收记录判断任务是否完成。完整环境、启动、观测和退出流程见[运行手册](docs/RUNBOOK.md)。

## 代码与实验入口

| 路径 | 用途 |
| --- | --- |
| `semantic_mapping/runtime/ovn/` | 检测、实例地图、规划、任务管理与复核 |
| `semantic_mapping/gazebo/` | 传感器启动门、单案例和批次运行 |
| `semantic_mapping/offline/` | 导航评分与已有证据的离线分析 |
| `config/benchmark/` | 实验清单、复核词表与独立验收合同 |

Small House 场景资产由工作区的 `go2_config` 提供，Hospital 由 `aws_robomaker_hospital_world` 提供。批次结果保存到 `/home/yk/ws/indoor_benchmark_runs/<world>/<run>/`。本仓库保存现役方法、配置、测试与便携结果，不包含运行所需的外部 ROS 包、场景资产、模型权重或原始实验录包。单案例、批次和独立评分命令见[室内实验指南](docs/INDOOR_GAZEBO_BENCHMARK.md)。近期结果和适用范围见[项目状态](docs/PROJECT_STATUS.md)。

此前的闭集语义建图、体素融合、CARLA 与 Lite3 实机路线已退役，不再是当前运行入口。旧实现和协议可在 Git 历史的 `23a7c38` 版本查阅；保留的少量历史文档仅供证据溯源。
