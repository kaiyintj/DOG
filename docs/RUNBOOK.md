# Go2 室内仿真运行手册

## 1. 通用准备

工作区应已有 ROS 2 Humble、Gazebo Classic、Go2 仿真、FAST-LIO 和 Nav2。OVN 使用可用的 CUDA、`/home/yk/ws/.venv_ovd/bin/python`、权重 `/home/yk/ws/.cache/ultralytics/yolov8l-worldv2.pt` 和本地文本编码权重 `/home/yk/ws/.cache/clip/ViT-B-32.pt`。使用其他工作区时设置 `OVN_WS`。

修改源码后，在工作区构建：

```bash
cd /home/yk/ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --packages-select semantic_mapping
source install/setup.bash
```

## 2. Gazebo 统一入口

终端 1 启动 Small House。默认 ROS 域为 216，Gazebo 端口为 11357。若已有会话占用，传入空闲的 `ros_domain_id` 和 `gazebo_master_uri`，并让查询终端使用同一 ROS 域。

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 launch semantic_mapping semantic_sim.launch.py \
  ontology_profile:=indoor7 world:=aws_small_house query_backend:=ovn \
  verify_policy:=static verification_partition:=P0 \
  navigation_enabled:=true gui:=false rviz:=false
```

医院场景使用相同入口。先按本节准备 ROS 环境，再运行以下命令。

```bash
ros2 launch semantic_mapping semantic_sim.launch.py \
  ontology_profile:=indoor7 world:=aws_hospital query_backend:=ovn \
  verify_policy:=static verification_partition:=P0 \
  navigation_enabled:=true gui:=false rviz:=false \
  ros_domain_id:=211 gazebo_master_uri:=http://127.0.0.1:11367
```

医院场景由工作区中的 `aws_robomaker_hospital_world` 包提供。场景所需的附加模型位于该包的 `fuel_models/` 目录，Git 忽略此目录，重建时需要保留。示例使用 ROS 域 211，查询终端也需设置 `ROS_DOMAIN_ID=211`。默认起点为 `(3.5, 1.0, 0.35)`，航向为 0 弧度。可通过 `world_init_x`、`world_init_y`、`world_init_z` 和 `world_init_heading` 调整起点。

传感器门检查控制器、IMU 和点云后启动 FAST-LIO。Nav2 使用 LiDAR 几何代价地图。OVN 转身通过 Nav2 Spin action 执行，保留扫掠足迹碰撞检查。控制器和行为服务器发布 `/cmd_vel_nav`，速度平滑器将最终速度发给 `/cmd_vel_champ`。相机、雷达与外参在 `config/ovn_sim.yaml`，可用 `ovn_config` 指定另一份文件。用 `Ctrl+C` 结束终端 1 启动的仿真。

### 查询目标

终端 2 确认导航与检测节点就绪，再发送一次 `chair` 或 `table`。使用了自定义 ROS 域时，同时替换下面的 `ROS_DOMAIN_ID`。

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
ros2 action info /navigate_to_pose
ros2 topic info /ovn/observations
ros2 topic pub --once /text_query std_msgs/msg/String '{data: chair}'
```

`/ovn/status` 记录查询、候选和复核状态，`/query_target_pose` 是目标实例估计，`/goal_pose` 是提交给 Nav2 的接近点。复核使用 `/ovn/verify_request` 与 `/ovn/verify_result`。可再开一个同域终端观察这些话题。速度链可通过 `ros2 topic info /cmd_vel_champ --verbose` 确认，导航模式由 `velocity_smoother` 发布最终速度。

`navigation_enabled:=false` 可用于观察模式。打开 `rviz:=true` 可在定位就绪后查看 FAST-LIO；固定坐标系用 `odom`。

## 3. 运行已有 OVN 案例

单案例和批次运行器使用带 `query_backend: ovn` 的清单。终端从工作区加载 ROS 环境，选择空闲的 ROS 域和 Gazebo 端口，并把结果写入新目录。

```bash
cd /home/yk/ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=226 GAZEBO_MASTER_URI=http://127.0.0.1:11366
ros2 run semantic_mapping run_indoor_semantic_benchmark \
  --manifest src/semantic_mapping/config/benchmark/small_house_g3_chair_20261114.yaml \
  --case static_rule_start_1_s7 \
  --output "/home/yk/ws/indoor_benchmark_runs/aws_small_house/$(date +%Y%m%d_%H%M%S)_ovn"
```

运行器完成观测、达到超时或在端内按 `Ctrl+C` 时，清理由本次运行启动的进程。输出中的 `result.json`、`simulation.log` 和 `record_dir/` 保存结果、运行日志和复核记录。

独立评分和批次格式见[室内实验指南](INDOOR_GAZEBO_BENCHMARK.md)。闭集实验和使用旧速度门控的历史批次从对应源码版本复现。论文结果与适用范围见[论文资料](paper/README.md)。
