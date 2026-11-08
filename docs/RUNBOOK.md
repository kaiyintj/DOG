# 运行手册

核对日期：2026-10-07

本手册只保存当前可执行流程。能力边界见 [PROJECT_STATUS.md](PROJECT_STATUS.md)，
室内实验定义和结果见 [INDOOR_GAZEBO_BENCHMARK.md](INDOOR_GAZEBO_BENCHMARK.md)。

## 1. 通用准备

以下示例假定工作空间为 `/home/yk/ws`：

```bash
export SEMANTIC_WS=/home/yk/ws
source /opt/ros/humble/setup.bash
source "$SEMANTIC_WS/install/setup.bash"
export HF_HOME="$SEMANTIC_WS/.cache/huggingface"
```

训练/单图工具已迁到 `semantic_mapping/offline/`，仿真启动门已迁到 `gazebo/`；
`ros2 run` 和 launch 的名称、参数不变。更新源码后需要重新构建，让安装入口指向新位置。

10 月 2 日起体素融合按平均质量乘有限点支持注入，长观测空窗最多增加本次一份预算；
`source_history_size: 32` 限制每体素、每相机的近期源图记录。三个感知后端及 CARLA
体素消融均保留源身份。规则、采样等价前提与回归命令见
[证据预算说明](FUSION_EVIDENCE_BUDGET.md)，旧实验的证据量与查询就绪时间需在当前版本复测。
后续审核已修正 ROS 时间边界：仅时钟自身回跳清理旧源与动态 TF；全帧重复或零贡献
不刷新语义输出观测时间，同源图像的新覆盖仍正常融合。
10 月 3 日补齐同步器和 IMU 缓存回跳清理、剪枝时间不回退及 CARLA 统一统计时刻。
导航桥的重试与超时检查使用稳定墙钟定时器，仿真暂停时仍能执行。
语义/不确定性输出的发布步长按成功融合帧计数，TF 丢帧和重复源不消耗发布名额。

只修改 `semantic_mapping` 后，定向构建该包：

```bash
cd "$SEMANTIC_WS"
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --packages-select semantic_mapping
source "$SEMANTIC_WS/install/setup.bash"
```

运行前确认模型与 ROS 入口：

```bash
cd "$SEMANTIC_WS/src/semantic_mapping"
python3 scripts/check_b_disk_runtime.py --backend segformer --ontology-profile indoor7
ros2 pkg executables semantic_mapping
```

如果预检失败，按它报告的缺项修复，不复制其他磁盘上的旧 `build/`、`install/` 或
`log/`。户外 SegFormer 改用 `--ontology-profile outdoor13`（默认）；CLIP 对比改用
`--backend clip`，不按 profile 选择缓存。预检检查默认模型文件和依赖，不证明运行推理或导航成功。
本地模型齐全且不需下载时，可设置 `HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1`，
避免启动时访问 Hugging Face；自定义 checkpoint 需单独确认文件和加载结果。

## 2. Gazebo 统一入口

室内和室外共用 `semantic_sim.launch.py`，不是两套运行代码：

| 场景 | 参数 |
| --- | --- |
| Small House | `ontology_profile:=indoor7 world:=aws_small_house` |
| School Parking Lot | `ontology_profile:=outdoor13 world:=school_parking_lot` |

每个仿真终端都先设置相同的隔离域：

```bash
export SEMANTIC_WS=/home/yk/ws
source /opt/ros/humble/setup.bash
source "$SEMANTIC_WS/install/setup.bash"
export HF_HOME="$SEMANTIC_WS/.cache/huggingface"
export ROS_DOMAIN_ID=216
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11357
```

启动新实验前，先在旧 launch 终端按 `Ctrl+C`。不要同时启动两个 Gazebo master、两个
FAST-LIO 或两个 GA-BSVM。

### 2.1 先键盘移动和建图

终端 1：启动 Small House、传感器、FAST-LIO、SegFormer、GA-BSVM 和 RViz：

```bash
ros2 launch semantic_mapping semantic_sim.launch.py \
  ontology_profile:=indoor7 \
  world:=aws_small_house \
  navigation_enabled:=false \
  gui:=true \
  rviz:=true \
  ros_domain_id:=216 \
  gazebo_master_uri:=http://127.0.0.1:11357
```

传感器门会等待控制器、连续稳定 IMU 和非空 LiDAR，再启动 FAST-LIO。RViz 因此不会
与 Gazebo 同时立刻出现；等待门通过后，它会由 FAST-LIO 启动。

终端 2：键盘控制 Go2：

```bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args --remap cmd_vel:=/cmd_vel_champ
```

此模式仍包含 SegFormer 与 GA-BSVM，只关闭 Nav2、Goal Bridge 和主动减速。键盘直接成为
`/cmd_vel_champ` 的发布者，所以不要同时启动自动导航速度链。

户外使用完全相同的两条命令，只替换终端 1 的场景参数：

```text
ontology_profile:=outdoor13 world:=school_parking_lot
```

### 2.1.1 一次采集后自动比较质量预算方法

2026-10-24 新增单入口，复用当日预试验的两个已保存 world 位姿。先关闭旧 Gazebo
及键盘控制，在一个普通终端执行：

```bash
bash /home/yk/ws/src/semantic_mapping/scripts/run_quality_comparison.sh
```

程序在 P0 附近出生、预热并反馈就位，自动完成 P0 30 秒、P1 20 秒、返回 P0 90 秒，
记录六个阶段后先关闭录包、再关闭仿真，核验实际阶段顺序/时长和话题/融合覆盖，最后
调用现有六方法评测。时长使用仿真时间；两个转场各最多 60 秒。位置/朝向允许偏差
为 0.07 m/0.08 rad，观察时长核验允许 1 秒录制误差。连续 2 秒的实际位姿变化用于
停稳判断；使用 CHAMP 支持的低速侧移，在 P0/P1 间作平面反馈，不复刻旧键盘路线。
真实位姿仅用于实验动作控制和离线参考，运行建图仍用 FAST-LIO；不属于导航验收。

默认位姿输入为
`/home/yk/ws/indoor_benchmark_runs/aws_small_house/20261024_视角预试验/config/`
中的 `reference_pose.yaml` 和 `perturbed_pose.yaml`。输入只读，原始数据不覆盖。
输出为场景根目录新建的 `<时间>_quality_comparison_<随机串>/`；入口显示完整路径。
运行过程看终端、`simulation.log` 和 `record.log`；离线计算看 `comparison.log`，
最终报告为 `comparison/README.md`，整轮状态为 `run_status.json`。

默认使用既有厨房 ROI `[5.4, -0.4, -0.15, 7.8, 3.4, 1.6]` 和零量程补偿，
配置在采集前写入 `config/protocol.json`。这是一次厨房局部表面比较，代表图像和
几何关联仍须核验；未自动声明视觉参考通过。六方法包含完整、旧预算、无源限制、
无界间隔及两个帧平均基线；不包含待实现的纯预算质量关闭消融。本入口不替代独立
重复、跨实例/场景泛化或完整自然污染专项统计。

`Ctrl+C` 中止本轮，程序尝试发送零速、关闭其启动的录包和仿真，并保留失败记录。
动作/录包/阶段检查失败时不进入比较。只检查环境和保存位姿、不启动仿真可运行：

```bash
bash /home/yk/ws/src/semantic_mapping/scripts/run_quality_comparison.sh --check-only
```

脚本逻辑的离线测试与环境预检不等于 Gazebo 动作或整轮运行通过；后者以新运行的
实际状态、日志和数据为准。

### 2.1.2 自然恢复输入测试与自动判读

先关闭旧仿真及键盘控制，在一个终端执行：

```bash
bash /home/yk/ws/src/semantic_mapping/scripts/run_natural_recovery_test.sh
```

此入口复用 10 月 24 日预试验，**参考和返回位置都沿原朝向后退 0.6 m**，扰动位置
不变。新参考位姿约为 `(4.11992, 0.50247, -0.22433 rad)`，在采集前固定；希望让
椅子更完整地进入图像，但它仍是待验证候选，不自动称为正确视角。仍采用 30/20/90
仿真秒、原动作/停稳与超时规则，自动采集和六方法比较；原始预测与质量均不改动。
这是新观察条件的单次输入可行性测试，不能视为原路线的独立重复。

输出新建在 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/<时间>_自然恢复测试_<随机串>/`。
终端打印路径和最终判读；完整六方法报告为 `comparison/README.md`，恢复专项报告
为 `recovery/README.md`，机器结果为 `recovery/summary.json`。

专项诊断按**同一三维体素 key**统计停稳恢复起点的初始错误、有效新源、正确新源、
首次稳定时间与最终稳定性，主要比较完整方法与仅旧质量预算。chair 为预先指定的
可行性目标，其余类别全部保留。恢复稳定仍要求六个不同正贡献新源更新后的地图
连续正确；输入可评价门槛预设为六个正确有效不同源。它们是两个不同条件，不能把
得到六个正确输入直接解释为地图已恢复。

| 判读代码 | 含义 |
|---|---|
| `NO_TARGET_REFERENCE` | 没有可用的 chair 局部参考。 |
| `NO_COMMON_INITIAL_ERROR` | 两方法没有共同初始错误 chair 体素，不能比较纠错。 |
| `NO_CORRECT_REOBSERVATION` | 共同错误体素没有正确有效新输入。 |
| `CORRECT_INPUT_INSUFFICIENT` | 有正确新输入，但未达到预设六个正确新源条件。 |
| `RECOVERY_EVALUABLE` | 至少有配对个案满足输入条件，查看实际恢复数量和时间；不代表效果通过。 |

只计点云与源图像采集时间均不早于 `clear_2` 的正有效更新；不拿另一把椅子或附近
正确体素替代原错误表面。返回转场中已纠正的错误不计入停稳后剩余错误的分母。
零覆盖、未重新观察、没有正确输入、未恢复和恢复后回错仍保留。几何候选标签与
代表 RGB 仍需核验，本测试也不能代替独立重复和泛化。

只做环境与新候选位姿预检，不启动仿真：

```bash
bash /home/yk/ws/src/semantic_mapping/scripts/run_natural_recovery_test.sh --check-only
```

对一个已完成六方法比较的旧批次单独生成诊断，可使用新空输出目录：

```bash
cd /home/yk/ws/src/semantic_mapping
python3 -m semantic_mapping.offline.assess_natural_recovery \
  --run /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261024_六方法对比 \
  --output /tmp/quality_recovery_audit_new
```

### 2.1.3 手动选视角、自动记录与计算

用于寻找自然错误表面能被正确重观测的条件。选择同一把厨房椅子的同一侧椅背，
初始参考看清该表面，不利阶段仍看见它但模型误分，恢复阶段让该表面持续被预测为
chair。模型预测仅辅助选视角，评价仍用独立几何参考；所有输入和寻找过程保留。
这是一条手动选视角预试验，之后须冻结可用位姿再做正式重复。

关闭旧 Gazebo/键盘控制后，终端 1：

```bash
bash /home/yk/ws/src/semantic_mapping/scripts/run_manual_recovery_test.sh
```

等待出现“请在终端2手动找参考视角”的提示，再在终端 2 执行：

```bash
bash /home/yk/ws/src/semantic_mapping/scripts/manual_recovery_drive.sh
```

键位为 `i` 前进、`,` 后退、`j/l` 转向、`k` 停车。初始选位最多 600 仿真秒，后面
两次切换各最多 180 仿真秒。每次按 `k` 停车后，切回终端 1 按回车；程序确认连续
停稳 2 仿真秒后才标记阶段，并自动观察 30/20/90 秒。计时期间勿操作方向键，看到
下一次选位提示再移动。阶段名仍为 `clear_1/oblique/clear_2`，坐标自动保存到
`config/manual_views.json`。只在选择阶段让键盘控制运动；程序不自动移动到预定位置。
在等候回车时输入 `q` 回车或在终端 1 按 `Ctrl+C` 可中止，数据保留。
收到回车应显示“已请求开始，等待实际位姿连续停稳2秒”，随后显示 `clear_1` 等阶段计时。
后台录包和 launch 的标准输入已隔离，避免 rosbag 键盘监听抢走回车。
若正在运行旧脚本且回车无响应：终端 2 按 `k` 后 `Ctrl+C`，终端 1 按 `Ctrl+C`
等清理结束；在终端 1 执行 `stty sane` 恢复终端状态，然后重新运行以上两个入口。
已有采集保留，新启动另建目录；修改文件不会自动修复已启动的旧进程。

在 RViz 添加两个 Image 显示，分别选择 `/d435i/image_raw` 和
`/segformer/color_mask`。优先关注同一块椅背是否仍可见，以及该表面是否持续为
chair，避免用另一把椅子的正确预测替代原表面。已冻结厨房 ROI 仍为
`[5.4, -0.4, -0.15, 7.8, 3.4, 1.6]`，本入口适用于该厨房区域的椅子。

录制自动包含 RGB、相机参数、原始 LiDAR/点云、IMU、TF、FAST-LIO/真值位姿、完整
类别后验、源身份、速度命令和阶段标记，以及实际融合输入。结束后自动关闭录包与
仿真，进行六方法对比和恢复诊断。终端 2 的键盘进程完成后按 `Ctrl+C` 关闭。

新目录为 `/home/yk/ws/indoor_benchmark_runs/aws_small_house/<时间>_手动恢复预试验_<随机串>/`。
主要查看 `recovery/README.md`、`recovery/summary.json` 和 `comparison/README.md`。
手动恢复专项在 `transition_to_clear`（不利观察结束）固定错误集合，并单列
“到达静止恢复视角时已正确”的初始错误，保留找视角期间已纠正者。正确新源数、六个
正贡献新源后的稳定性和首次稳定时间均从 `clear_2` 停稳后计，转场输入不用于满足
静止新源门槛。旧六方法报告仍使用其原 `clear_2` 分母，两个报告的分母需按定义区分。

只做环境预检、不启动仿真：

```bash
bash /home/yk/ws/src/semantic_mapping/scripts/run_manual_recovery_test.sh --check-only
```

### 2.1.4 既有记录的经典融合规则比较

入口为 `semantic_mapping.offline.compare_classical_fusion`。只读完成且原核验通过的
`comparison/` 与 `fusion_trace/`，不重新推理、录包或启动 ROS/Gazebo。
完整方法调用当前 VoxelMap；投票、算术平均、质量加权平均、递归贝叶斯与几何平均
共享同一帧内质量加权分布、实际源接纳与几何保留，仅替换跨帧规则。
它评价的是共同前端下的融合适配，不是公开方法完整系统复现。

在一个终端执行，`--output` 须为新的或空的结果目录：

```bash
cd /home/yk/ws/src/semantic_mapping
PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/semantic_mapping_matplotlib \
python3 -m semantic_mapping.offline.compare_classical_fusion \
  --runs /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261024_六方法对比 \
         /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261024_204130_自然恢复测试_效果暂不好 \
         /home/yk/ws/indoor_benchmark_runs/aws_small_house/20261024_222643_手动恢复预试验_ey05kmtd \
  --output /home/yk/ws/indoor_benchmark_runs/aws_small_house/<时间>_经典融合对比
```

成功时输出 `CLASSICAL_COMPARISON_COMPLETE`，结果状态为 completed；主报告为
`README.md`，汇总为 `final_metrics.csv` 与 `summary.json`，各记录保留完整概率 NPZ
及逐体素恢复 CSV。`Ctrl+C` 可中止，失败目录保留，不覆盖原结果。
不同记录的参考域和视角不同，不将本组三条记录解释为同协议独立重复。

### 2.2 RViz 显示

Fixed Frame 使用 `odom`。根据需要添加以下 display：

| 类型 | Topic | 用途 |
| --- | --- | --- |
| Odometry | `/Odometry` | FAST-LIO 位姿 |
| PointCloud2 | `/cloud_registered` | 当前配准点云 |
| PointCloud2 | `/Laser_map` | FAST-LIO 地图 |
| PointCloud2 | `/semantic_cloud` | GA-BSVM 类别地图，Color Transformer 选 RGB8 |
| PointCloud2 | `/uncertainty_cloud` | 融合不确定度 |
| OccupancyGrid | `/semantic_cost_map` | 语义代价地图 |
| Image | `/segformer/color_mask` | 分割可视化 |
| PoseStamped | `/query_target_pose` | 目标估计 |
| PoseStamped | `/goal_pose` | 语义约束接近点，交由 Nav2 规划执行 |

如果 RViz 没打开，先确认传感器门是否已成功退出，再确认进程：

```bash
ros2 node list
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered
```

### 2.3 在同一张地图上转入语义导航

1. 在键盘终端按 `Ctrl+C`，停止它发布 `/cmd_vel_champ`。
2. 保持终端 1 的 Gazebo、FAST-LIO、SegFormer 和 GA-BSVM 继续运行。
3. 新开终端启动 Nav2、主动感知减速和 Goal Bridge。

室内：

```bash
export SEMANTIC_WS=/home/yk/ws
source /opt/ros/humble/setup.bash
source "$SEMANTIC_WS/install/setup.bash"
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1

ros2 launch semantic_mapping nav_sim.launch.py \
  use_sim_time:=true \
  odom_topic:=/Odometry \
  active_perception_params_file:="$SEMANTIC_WS/src/semantic_mapping/config/semantic_mapping_sim_indoor.yaml" \
  active_perception_enabled:=true \
  goal_bridge_enabled:=true
```

Gazebo 入口默认使用 `config/nav2_sim_params.yaml`。它仍保留点云和语义代价层供规划使用，
但关闭 RPP 的预测碰撞 veto；历史 Small House 到达案例使用了此设置，当前代码仍需复测。真实机仍使用 `nav2_params.yaml`，不要把这个仿真参数文件用于实机。

户外只把参数文件改为：

```text
/home/yk/ws/src/semantic_mapping/config/semantic_mapping_sim_livox.yaml
```

此时速度链是：

```text
Nav2 /cmd_vel -> active_perception_node -> /cmd_vel_champ -> CHAMP
```

确认 action 和单一最终速度发布者：

```bash
ros2 action info /navigate_to_pose
ros2 topic info /cmd_vel_champ --verbose
```

`/cmd_vel_champ` 应只有主动感知节点这一条自动控制发布链。发现键盘仍是发布者时，不要发送
导航目标，先停止键盘。

也可以从一开始就令终端 1 使用 `navigation_enabled:=true`，一次启动完整链；但首次观察
场景时，建议先用键盘模式确认传感器、定位和地图。

### 2.4 查询目标

正常导航不需要预先监听任何 topic。只要终端 1 的语义主链和终端 3 的 Nav2 仍在运行，
新开一个已设置相同 ROS domain 的终端直接查询：

```bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 run semantic_mapping semantic_query chair
```

该命令会等待 GA-BSVM 的 `/text_query` 订阅者出现、发布一次查询后退出。GA-BSVM 找到
target 和 approach goal 后，Goal Bridge 会自动交给 Nav2。旧命令
`ros2 run semantic_mapping clip_query chair` 仍可用，但只是兼容别名，不表示必须使用
CLIP backend。

户外直接查询：

```bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 run semantic_mapping semantic_query car
```

只有需要调试时，才在查询前另开终端监听瞬时结果。显式写消息类型可以避免 ROS 2 CLI
自动发现缓存导致的类型判断失败：

```bash
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 topic echo /query_target_pose geometry_msgs/msg/PoseStamped --once
```

```bash
ros2 topic echo /goal_pose geometry_msgs/msg/PoseStamped --once
```

当前 Small House 也可直接查询 `table`。`floor` 不可查询，场景不存在或证据不足的目标应
保持不发布 `/goal_pose`，这是失败关闭，不是节点崩溃。

### 2.5 观察 GA-BSVM、导航和减速

```bash
ros2 topic hz /segformer/project_posterior
ros2 topic hz /semantic_cloud
ros2 topic echo /nav_goal_bridge/status
ros2 topic echo /semantic_speed_scale
ros2 topic echo /perception_mode
```

`/semantic_speed_scale` 是主动感知速度倍率。室内配置中，正常倍率范围为 0.65–1.0；路径
缺少地图支持或必要输入过期时降到 0.65；速度命令超过 0.25 秒未更新时
watchdog 发布零速。不确定性点云按最新融合观测的源时间判断过期，包含 TF 等待时间。
`STALE[...]` 会在 `/perception_mode` 中说明缺少或过期的输入。
原 0.3 下限将 Nav2 的 0.16 m/s 接近命令缩小为约 0.05 m/s，实际 Go2 在清晰地面上的
末段前进仅约 0.005 m/s；室内下限调整用于保持可执行步态。其它 profile 不变。

这些话题证明减速链在运行，不单独证明减速提高了 Navigation Success。正式收益需要同一
world、start、query、seed 和障碍条件下做 OFF/ON 对比。

## 3. Small House benchmark runner

`config/benchmark/small_house_manifest.yaml` 是可追踪的实验说明：world、目标真值、起点、case、
seed 和 checkpoint。它不是 Gazebo world，也不是一次运行产生的日志。

运行一个失败关闭 smoke：

```bash
export SEMANTIC_WS=/home/yk/ws
source /opt/ros/humble/setup.bash
source "$SEMANTIC_WS/install/setup.bash"
export HF_HOME="$SEMANTIC_WS/.cache/huggingface"
cd "$SEMANTIC_WS/src/semantic_mapping"

RUN_ID="$(date +%Y%m%d_%H%M%S)"
RESULT_ROOT="$SEMANTIC_WS/indoor_benchmark_runs"
ros2 run semantic_mapping run_indoor_semantic_benchmark \
  --manifest config/benchmark/small_house_manifest.yaml \
  --case floor_nonqueryable \
  --output "$RESULT_ROOT/aws_small_house/$RUN_ID/floor_nonqueryable"
```

可用 case 以 manifest 为准。先运行 `validate_kitchen_close` 验证起点，再运行
`chair_kitchen` 或 `table_kitchen`。runner 会创建目标输出目录，因此不要复用已存在路径。

另有 `chair_kitchen_facing`（厨房位置，朝向 -1.3 rad）与 `chair_dining_southeast`。
室内接近距离下限为 1.3 m、期望为 1.4 m，搜索半径为 2.5 m，并要求机器人同侧
落点；单个道路
体素可通行不代表机器人足迹有净空。原厨房朝向的识别失败和旧 1.0 m 接近点的停滞
结果均保留在 10 月 3 日本机批次中。
室内 SegFormer 每次成功融合均发布语义/不确定性点云，避免 TF 丢帧下低频抽样造成
输出过期；实际仿真仍保留输入有效性检查。

当前 Small House 按静态环境运行：室内 `evidence_decay=1.0`、`voxel_ttl_sec=0.0`，
已经观察到的目标不因看向别处或短时遮挡而按时间遗忘。总证据、地图半径和容量仍有
上限，传感器过期与控制超时仍照常检查。动态环境不适用该 preset；户外和 Lite3 参数
保持原样。静态回归可在通用准备后运行：

```bash
cd "$SEMANTIC_WS/src/semantic_mapping"
PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
python3 -m pytest -q -p no:cacheprovider test/test_indoor_static_memory.py
```

它验证固定输入下的静态记忆与纠错，不替代下面的真实 Gazebo 查询、到达和停止验收。

`chair_kitchen_motion_revisit` 在同样低头建图后实际前进约 .4 m、转离约 120°、停留
45 sim s、转回原方向再查询。命令固定 20 Hz，通过已有主动感知速度链；GT 只验收。
运行方式与下面相同，只替换 case 和使用新输出目录。该 case 自动保存 `fusion_trace/`
与 `views/`；完成后可运行 `python3 -m semantic_mapping.offline.replay_fusion_trace <输出目录>`
比较相同实际输入下的原/慢/不衰减地图。它不执行反事实导航，也不证明同实例确认。

静态确认的定义与冻结口径见 [STATIC_CONFIRMATION.md](STATIC_CONFIRMATION.md)。
室内交互启动默认 `age`，可用 launch 参数 `confirmation_policy:=none` 选择
原查询行为。benchmark 的 `--confirmation-policy` 显式选择
`none/always/age/age_quality`，默认 `none`。当前只覆盖 SegFormer 类别查询发布前的
确认，不包括 Nav2 失败后自动换候选。GT 不进入预测、候选、确认或策略指令；
运行器仅将它用于独立验收及无效试验中止，保留既有姿态/定位运行检查。

单终端运行一臂（前提是已按通用准备构建、本地 ADE20K 模型可用，隔离域无其它节点）：

```bash
export ROS_DOMAIN_ID=228 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11368
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
ros2 run semantic_mapping run_indoor_semantic_benchmark \
  --manifest config/benchmark/small_house_manifest.yaml \
  --case chair_kitchen_confirmation_long_gap \
  --confirmation-policy age_quality \
  --output "$RESULT_ROOT/aws_small_house/${RUN_ID}_static_confirmation/long_gap_age_quality"
```

替换 policy 并使用不同输出目录即可做四臂；保持其它配置和机器负载相同，所有失败
都保留。runner 自动执行低头建图、实际移动、75 sim s 空窗、回看、查询及停止，
按预算退出或流程结束后清理自己启动的仿真。`unconfirmed` 是确认未完成，不算导航
成功；只有桥接匹配的 `SUCCEEDED` 与 5 sim s GT 停稳同时成立才通过功能链。
结果目录保留 `result.json`、`fusion_trace/`、`robot_description.urdf` 与日志。
停止后可运行 `python3 -m semantic_mapping.offline.static_attribution <输出目录>`，
生成 `attribution.json` 和同帧叠图；只在已登记椅子/桌子视觉几何范围内做代理归因。

`chair_kitchen_mapping_pitch` 在同一厨房起点增加预先定义的低头建图：定位预热后，
3 sim s 渐变至机身 pitch +0.30 rad、保持 10 sim s、3 sim s 恢复，至少再观察 5 sim s。
实际姿态恢复水平才查询。MID360 真实射线在水平静止时看不到约 2.34 m 内的地面，
此用例补采近处地面；室内接近点还要求位于 `robot_odom_z - 0.225 m` 上下 0.10 m。
低头建图与原静止流程分别记录，GT 只作观测与验收。
10 月 3 日当前配置已通过该用例，原始结果与全部尝试见
[复验批次](results/indoor_gazebo_20261003/README.md)。

正例从查询发出起最多观察 90 秒仿真时间，并保留 300 秒墙钟上限。Nav2 成功后继续
观察 5 秒仿真时间：需收到新的最终控制命令，最终线/角速度不超过 0.001 m/s、rad/s，
GT 水平位移不超过 0.05 m，才判停止通过。`result.json` 中 `passed=true` 且
`recording.stop_observation.passed=true` 表示本次功能链到达与停止通过；只有 accepted
回执不够。失去有效输入或仿真退出会提前结束；需要中止时在运行终端按 Ctrl+C。

`/home/yk/ws/indoor_benchmark_runs/` 是统一的本机实验结果根目录，和源码仓库分开保存。
正式公开结果应从 `result.json` 提炼为小型表格或报告，不把 ROS logs、`simulation.log` 或诊断
压缩包提交到 `docs/`。

## 4. M2DGR Bag：SegFormer 主线

Bag 只验证感知、定位、语义融合和目标生成，不验证机器人执行。

终端 1：

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 launch fast_lio mapping.launch.py \
  config_file:=m2dgr.yaml use_sim_time:=true rviz:=true
```

终端 2：

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
export HF_HOME=/home/yk/ws/.cache/huggingface
export OMP_NUM_THREADS=4 MKL_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4
ros2 run semantic_mapping segformer_node --ros-args \
  --params-file /home/yk/ws/src/semantic_mapping/config/semantic_mapping_m2dgr.yaml \
  -p use_sim_time:=true -p device:=cpu
```

终端 3：

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 run semantic_mapping ga_bsvm_node --ros-args \
  --params-file /home/yk/ws/src/semantic_mapping/config/semantic_mapping_m2dgr.yaml \
  -p semantic_backend:=segformer -p use_sim_time:=true
```

终端 4，CPU 推理先用低速播放：

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
ros2 bag play /home/yk/Downloads/gate_03_ros2 \
  --topics /velodyne_points /handsfree/imu /camera/color/image_raw/compressed \
  --rate 0.1 --clock 100 --read-ahead-queue-size 10000
```

先查询 `car`。查询时地图证据不足会在地图 revision 变化且距离上次尝试至少 1 秒后重试；
每轮查询尝试最多评估两个候选，只有接近点确认可行后才发布 target/goal。收到新查询或被
能力门拒绝后结束当前重试。

## 5. CLIP 对比路线

CLIP 只作为开放词汇对比。M2DGR 的 FAST-LIO 和 Bag 播放不变，将语义节点替换为：

```bash
ros2 run semantic_mapping clip_node --ros-args \
  --params-file /home/yk/ws/src/semantic_mapping/config/semantic_mapping_m2dgr.yaml \
  -p use_sim_time:=true
```

GA-BSVM 使用：

```bash
ros2 run semantic_mapping ga_bsvm_node --ros-args \
  --params-file /home/yk/ws/src/semantic_mapping/config/semantic_mapping_m2dgr.yaml \
  -p semantic_backend:=clip -p use_sim_time:=true
```

不要同时启动 `clip_node` 与 `segformer_node`，也不要启动两个 GA-BSVM。`/query_feature`
有消息只表示文本已编码，最终结果仍以 `/query_target_pose` 和 `/goal_pose` 为准。

## 6. 常见问题

### 没有语义地图

按数据流顺序检查：

```bash
ros2 node list
ros2 topic hz /segformer/project_posterior
ros2 topic hz /cloud_registered
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic hz /semantic_cloud
```

posterior 正常而融合点长期为 0 时，检查 CameraInfo、LiDAR–camera 外参、时间同步和 QoS。
Indoor-7 正常后验编码应为 `16FC8`。

### 查询没有 target 或 goal

先读 GA-BSVM 日志中的能力回执和拒绝原因：

- `unsupported`：checkpoint 没有该类；
- `unresolved`：当前 profile 没有该查询或别名；
- `nonqueryable`：类别用于结构/通行性，不是目标；
- `not_ready`：profile、posterior 或标定能力尚未就绪；
- accepted 但无 target/goal：检查类别主导体素、证据阈值、聚类、可通行支持及接近距离；
- 当前代码在接近点有效后才发布 target/goal；只收到其中之一时，先查订阅时机和通信；
- 有 goal 但不移动：查看 Goal Bridge、Nav2 costmap 与规划器日志。

不要通过把 unknown 强映射为目标类、关闭类别主导门或取消安全接近约束来伪造正例。

### 有 goal 但机器人不动

```bash
ros2 node list | rg nav_goal_bridge_node
ros2 action info /navigate_to_pose
ros2 topic hz /cmd_vel
ros2 topic hz /cmd_vel_champ
ros2 topic echo /nav_goal_bridge/status
```

action 不可用时检查 Nav2 生命周期；有 `/cmd_vel` 但没有 `/cmd_vel_champ` 时检查主动感知
节点及其 stale 原因；两者都有而不移动时检查 CHAMP 控制器和最终速度话题的发布者数量。

### Gazebo 或 ROS 图混入旧进程

回到启动旧实验的终端逐一 `Ctrl+C`。确认 11357 端口和 domain 216 不再由旧实验占用后，
再启动新 world。不要用全局进程清理命令误伤其他 ROS 工作。

## 7. 结果与专题入口

- 室内 Gazebo：[INDOOR_GAZEBO_BENCHMARK.md](INDOOR_GAZEBO_BENCHMARK.md)
- Lite3 实机：[LITE3_REAL_HANDOFF.md](LITE3_REAL_HANDOFF.md)
- CARLA 图像：[CARLA_IMAGE_BENCHMARK.md](CARLA_IMAGE_BENCHMARK.md)
- CARLA 三维可靠性：[CARLA_RELIABILITY_BENCHMARK.md](CARLA_RELIABILITY_BENCHMARK.md)
- 电动自行车训练：[SEGFORMER_EBIKE_FINETUNE.md](SEGFORMER_EBIKE_FINETUNE.md)

Lite3 命令集中在下方第 8 节，已有证据和运动门禁集中在实机交接文档。

## 8. Lite3 实机传感器采集与上机前清单

Lite3 机载 Jetson 使用 Ubuntu 20.04、ROS 2 Foxy 和厂商工作区。第 8.2–8.4 节在机器狗
SSH 终端执行，不使用第 1 节的 Humble 环境；第 8.8–8.9 节在开发电脑执行。传感器数据和 Bag 都保存在机器狗
本地，因此机器狗不需要访问互联网，也不依赖电脑与机器狗之间的 DDS 组播。

### 8.1 已确认接口

| 数据 | 话题 | 类型 | 实测频率 |
| --- | --- | --- | --- |
| Mid360 点云 | `/timefix/lidar` | `livox_ros_driver2/msg/CustomMsg` | 约 10 Hz |
| Mid360 IMU | `/timefix/imu` | `sensor_msgs/msg/Imu` | 约 200 Hz |
| D435I 彩色图像 | `/camera/color/image_raw` | `sensor_msgs/msg/Image` | `424x240` Bag 中约 15 Hz |
| D435I 内参 | `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Bag 中约 15 Hz |

`/timefix/lidar` 的 `header.stamp`、`timebase` 和点偏移已恢复为同一时间基准。这里的频率
只证明消息与录包链路可用，不等于 LiDAR、IMU 和相机外参或硬件同步已经完成标定。

### 8.2 终端 1：Mid360 与 IMU

机器狗保持趴下，在第一个 SSH 终端执行：

```bash
source /opt/ros/foxy/setup.bash
source ~/lite_cog_ros2/driver/mid360_ws/install/setup.bash

LIVOX_CONFIG=~/lite_cog_ros2/driver/mid360_ws/src/livox_ros_driver2-master/config/MID360_config.json

ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p xfer_format:=1 \
  -p multi_topic:=0 \
  -p data_src:=0 \
  -p publish_freq:=10.0 \
  -p output_data_type:=0 \
  -p frame_id:=rslidar \
  -p user_config_path:="$LIVOX_CONFIG" \
  -p cmdline_input_bd_code:=livox0000000001 \
  -r /livox/lidar:=/timefix/lidar \
  -r /livox/imu:=/timefix/imu
```

该终端持续运行，不要再启动第二个 Livox 驱动。

### 8.3 终端 2：D435I

第二个 SSH 终端执行：

```bash
source /opt/ros/foxy/setup.bash
source ~/lite_cog_ros2/driver/realsense_ws/install/setup.bash

ros2 launch realsense2_camera dr_camera_launch.py \
  enable_color:=true \
  color_width:=424 \
  color_height:=240 \
  color_fps:=15.0 \
  enable_depth:=true \
  depth_width:=424 \
  depth_height:=240 \
  depth_fps:=15.0 \
  enable_pointcloud:=false \
  enable_sync:=true
```

2026-07-26 使用 `rs-enumerate-devices` 确认该 D435I 原生支持 Color RGB8 和 Depth
Z16 的 `424x240@15Hz` 模式。相对原来的 `640x480`，彩色图每帧数据量约降低 67%，
更适合 Jetson 同时写入 LiDAR、IMU 和原始 RGB。当前厂商 wrapper 的纯彩色模式曾出现
“话题存在但没有图像”的情况，因此保留同分辨率深度流作为稳定启动基准；采集脚本
不会记录深度图。启动时短暂出现
`control_transfer ... error 11` 可以记录为警告。若它持续刷屏并伴随图像停流，应停止本次采集并检查 USB 供电、带宽和驱动，再重启传感器。

### 8.4 静止录制与验收

机器狗终端 3：前两个传感器终端保持运行，使用已部署到 `~/lite3_tools` 的当前脚本。
脚本依赖同目录的 `verify_lite3_capture.py` 和 `audit_lite3_timestamps.py`。

```bash
source /opt/ros/foxy/setup.bash
source ~/lite_cog_ros2/driver/mid360_ws/install/setup.bash
bash ~/lite3_tools/record_lite3_sensors.sh
```

输出位于机器狗 `~/lite3_bags/`；以脚本打印的本次目录为准。录制中保持静止，
需要提前结束时在录制终端按 Ctrl-C，等待 recorder 完成关闭。通过要求为四路输入
频率、共同时间窗和 header 连续性满足脚本门限；报告中的接收调度警告不等同于
传感器 header 断流。已有推荐静止 Bag，无配置或安装变化时不重复录制。

TF 权威、受控运动与 SDK 桥接的门限见 [Lite3 交接第 6 节](LITE3_REAL_HANDOFF.md#6-运动前不可跳过的阻塞项)。
这里的传感器、录制和离线命令均不授权底盘运动。

### 8.8 开发电脑离线结构烟测

电脑终端：需本地 CLIP 权重、至少 8 GiB 空间和当前工作区。先检查运行环境，
只有 `OVERALL=B_DISK_RUNTIME_READY` 后才运行；环境检查失败先处理依赖，不回放 Bag。

```bash
source /opt/ros/humble/setup.bash
source /home/yk/ws/install/setup.bash
cd /home/yk/ws/src/semantic_mapping
export HF_HOME=/home/yk/ws/.cache/huggingface
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
python3 scripts/check_b_disk_runtime.py --backend clip
```

环境检查通过后：

```bash
bash scripts/run_lite3_offline_smoke.sh \
  --input /home/yk/ws/lite3_bags/lite3_concurrent_20260818_203250_HsW1R7 \
  --work-root /home/yk/ws/lite3_offline_runs
```

默认 CPU CLIP、隔离 domain 42、仅本机 DDS、0.1 倍速；脚本不启动 Nav2 或运动桥。
每次运行在指定目录下创建独立批次，保留参数、Git 状态、日志、merged/output Bag
和验收报告。Ctrl-C 会清理本次进程组并记录 `ABORTED`；不要删除源 Bag。

通过状态 `ALGORITHM_STATIC_PASS_NON_GEOMETRIC` 仅证明静止输入的软件链通过。
当前 CLIP 帧携带源图 Header，投影按观测时间匹配 TF；真实运动同步、几何精度和
实机执行仍需独立验收。实机标定和运动开关继续关闭。

### 8.9 离线复现与迁移备份清单

当前只保留 8 月 23 日完整 B 盘烟测。8 月 21 日精简迁移归档已于 2026-10-11
按用户要求删除，不再提供该目录的验证或还原入口。只读查看保留材料：

```bash
RUN_DIR=/home/yk/ws/lite3_offline_runs/lite3_clip_smoke_20260823T030733Z_wR2TtN
cat "$RUN_DIR/OVERALL"
test -f "$RUN_DIR/manifest.json"
test -f "$RUN_DIR/merged/merged_0.db3"
test -f "$RUN_DIR/output_bag/output_bag_0.db3"
```

历史状态为 `ALGORITHM_STATIC_PASS_NON_GEOMETRIC`。以上仅检查状态记录和材料存在性，
不等于重新验证数据或当前算法。源 Bag、两个输出 Bag、manifest 和报告一起保留，
历史来源路径不改写。`verify_lite3_migrated_archive.py` 仅适用于另行恢复的旧精简格式，
不能验证当前完整烟测。环境复验按第 8.8 节重新运行，输出到新目录。
各状态含义见 [Lite3 交接](LITE3_REAL_HANDOFF.md)。
