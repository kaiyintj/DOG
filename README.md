# DOG · Go2 低机位开放词汇目标导航

在 ROS 2 Humble 和 Gazebo Classic 中运行 Go2 低机位室内开放词汇目标导航（OVN）。YOLO-World 检测与 RGB/LiDAR 投影生成三维实例候选，任务节点可在发出接近目标前执行原地复核。FAST-LIO 提供定位，Nav2 负责规划与控制。

当前查询入口支持 `chair`、`table`、`sofa` 和 `bed`。正式闭环评测覆盖 Small House 的 `chair`、`table` 和 G4.3 Hospital 的 `chair`、`sofa`；医院 `table`、`bed` 仅作准入复测或诊断，未纳入医院正式矩阵。Nav2 使用 LiDAR 几何代价地图，速度平滑器直接将控制命令发到 `/cmd_vel_champ`。复核方法、实验结果与便携数据见[论文资料](docs/paper/README.md)。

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
