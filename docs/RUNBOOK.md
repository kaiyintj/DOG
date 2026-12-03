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

终端 2 确认导航与检测节点就绪，再从以下示例中选择一条查询。使用了自定义 ROS 域时，同时替换下面的 `ROS_DOMAIN_ID`。

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
ros2 action info /navigate_to_pose
ros2 topic info /ovn/observations
ros2 topic pub --once /text_query std_msgs/msg/String '{data: chair}'
```

属性查询支持短语或 JSON，任选一条：

```bash
ros2 topic pub --once /text_query std_msgs/msg/String '{data: "blue chair"}'
ros2 topic pub --once /text_query std_msgs/msg/String '{data: "red wooden chair"}'
ros2 topic pub --once /text_query std_msgs/msg/String 'data: >-
  {"category":"chair","color":"red","attributes":["wooden"]}'
```

`category` 是单个基础类。`color` 可选，也可用单元素 `colors` 数组。`attributes` 可选，例如 `["wooden","modern"]`。颜色、材质与风格各限一项。跨物体关系如 `chair next to table` 会被拒绝。

[扩展词表](../config/ovn_vocabulary.yaml)登记基础类别和同义词，例如 `fridge` 映射为 `refrigerator`。查询已登记扩展类或词表外的新基础类时，任务进入 `WAIT_VOCAB`。检测节点为当前查询更新 V0/V2 基础词表，返回 `active_query_ready` 和 `v0_words`。属性词只用于属性复核。

属性复核读取[冻结配置](../config/attribute_ovn.yaml)的本地缓存：

- 模型 `/home/yk/ws/.cache/ovn_stage1c_encoder/hub/models--timm--ViT-B-16-SigLIP/snapshots/41f575766f40e752fdd1383e9565b7f02388c1c4/open_clip_model.safetensors`
- 分词器 `/home/yk/ws/.cache/ovn_stage1c_encoder/tokenizer`

使用 `verify_policy:=static verification_partition:=P0` 才能发送属性查询。属性查询开始时经 `/ovn/active_query` 异步预加载 SigLIP。`VERIFY_LOOK` 等待预加载结束，随后才启动 `VERIFY_WAIT` 的 10 仿真秒窗口。类别 Step A 通过后执行属性评分。纯类别查询不触发 SigLIP 加载。兼容入口 `verify_policy:=none` 关闭全部复核，此时使用纯类别查询。

属性复核在已同步的 RGB+LiDAR 帧内使用 LiDAR 前景。目标点云稀疏、投影覆盖不足或 3D lift 失败时回退到 `raw_bbox`，传感器同步与 TF 门控沿用基线。

`/ovn/status` 记录查询、候选和复核状态，`/query_target_pose` 是目标实例估计，`/goal_pose` 是提交给 Nav2 的接近点。复核使用 `/ovn/verify_request` 与 `/ovn/verify_result`。以 `/ovn/status` 上 TaskManager 的 `verification_decision` 作为在线任务最终判定，通过 `query_id` 和 `request_id` 对应感知侧 `record_dir/verify.jsonl` 原始复核记录。可再开一个同域终端观察这些话题。速度链可通过 `ros2 topic info /cmd_vel_champ --verbose` 确认，导航模式由 `velocity_smoother` 发布最终速度。

`navigation_enabled:=false` 可用于观察模式。打开 `rviz:=true` 可在定位就绪后查看 FAST-LIO；固定坐标系用 `odom`。

### 已验证范围与已知限制

- 论文冻结 G4.2/G4.3 使用发布分支 `publish/ovn-20261129` 的代码、清单与合同。Stage 2 的 26/26 原版纯类别回归用例均确认零 SigLIP 加载。
- Stage 2c（`20261202_190422_63510`）受控双椅 6 个彩色回合均到达目标附近，`wait_timeout`、错色发布、禁止接触均为 0。冻结的 Nav2 `PositionGoalChecker` 不约束终末朝向，独立严格验收通过 1/6，其余回合同实例视线检查未通过。
- Stage 2d（`20261202_195324_93206`）实测了词表注入与静态复核链路。扩展类在原版 Small House 受冻结 V2 检测置信度 `conf=0.25` 限制，未通过静态验收门，计划中的正式导航回合完成 0/4。
- 黑、白、灰在低光照下有歧义。材质与风格覆盖解析、在线评分与单测，严格的属性 benchmark 验收目前仅覆盖颜色。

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
