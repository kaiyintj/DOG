# Go2 室内实验指南

仿真启动、查询和退出步骤见[运行手册](RUNBOOK.md)。

## Small House 的房间与世界变体

`world:=aws_small_house` 加载整套住宅。以下区域可从本机已装世界里的家具实例辨认。

| 区域 | 场景物体 |
| --- | --- |
| 厨房／餐区 | 炉台、冰箱、餐桌和餐椅 |
| 客厅／电视区 | 沙发、茶几和电视柜 |
| 阳台 | 阳台桌和椅子 |
| 卧室及书桌角 | 床、床头柜和书桌 |

在同一张地图换起点时，可用启动参数 `world_init_x`、`world_init_y` 和 `world_init_heading`，或用清单中的 `robot_starts`。Small House 正式闭环评测覆盖 `chair` 和 `table`，当前查询入口还支持 `sofa` 和 `bed`。

本机装有 `small_house.world` 和移除了床实例的 `small_house_no_bed.world`。后者是同一住宅布局的变体，启动时用 `world:=` 传入其绝对路径。

## 医院场景

`world:=aws_hospital` 加载 AWS 医院的单层世界，包含走廊、病床、轮椅和候诊座椅。场景由工作区的 `aws_robomaker_hospital_world` 包提供，启动命令见[运行手册](RUNBOOK.md)。

G4.3 医院正式矩阵冻结为 chair（22 个目标、2 个起点）与 sofa（3 个目标、1 个起点），种子 7、17，none/static(P0) 配对，共 12 回合。table、bed 不纳入正式清单。医院对应的清单及合同：

- [医院 G4.3 多类清单](../config/benchmark/hospital_g43_multiclass_20261126.yaml)
- [chair 独立验收合同](../config/benchmark/hospital_navigation_acceptance_chair_20261126.json)
- [sofa 独立验收合同](../config/benchmark/hospital_navigation_acceptance_sofa_20261126.json)

[AWS 医院世界](https://github.com/aws-robotics/aws-robomaker-hospital-world/tree/ros2)

## 当前维护入口：实验运行、独立验收与查询协调

当前运行器使用 OVN 检测、实例地图和复核，导航使用 LiDAR 几何代价地图。ROS 记录器等待 RGB、注册点云、OVN 观测、定位和 Nav2 就绪，再发送一次清单指定的查询。

单案例和批次共用进程管理。批次记录全部尝试，查询或目标发出后保留本次结果。独立评分按明确合同记录同一个真实实例的距离、视线、匹配动作、停稳和接触证据。GT 供评分使用。

### 只读评分

在工作区终端加载 ROS 环境，并指定现有的案例输出目录、验收合同和新的输出文件。独立评分读取已有记录。

```bash
cd /home/yk/ws
source /opt/ros/humble/setup.bash
source install/setup.bash
run_dir=/path/to/existing/run
ros2 run semantic_mapping score_navigation_task \
  --run-dir "$run_dir" \
  --contract src/semantic_mapping/config/benchmark/chair_navigation_acceptance_v2_20261108.json \
  --output "/tmp/dog_task_acceptance_$(date +%Y%m%d_%H%M%S).json"
```

已有接触记录时，可传入 `--contact-audit` 和记录路径。验收合同应与目标类别和实际采集流程匹配。

### 后续批次运行

以下命令使用已登记的 OVN 案例。先按[运行手册](RUNBOOK.md)准备工作区、隔离域和模型，再选择新输出目录。

```bash
cd /home/yk/ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=226 GAZEBO_MASTER_URI=http://127.0.0.1:11366
ros2 run semantic_mapping run_indoor_semantic_batch \
  --manifest src/semantic_mapping/config/benchmark/small_house_g3_chair_20261114.yaml \
  --case static_rule_start_1_s7 \
  --nav-params-file src/semantic_mapping/config/nav2_sim_geometry_params.yaml \
  --output "/home/yk/ws/indoor_benchmark_runs/aws_small_house/$(date +%Y%m%d_%H%M%S)_ovn_batch"
```

需要记录接触时，用 `--contact-plugin` 指定已编译的插件，按验收合同重复传入 `--allowed-contact-model`。

`config/` 保存实际清单和显式提供的导航参数或验收合同。`trials/<case>/attempt_<n>/` 保存每次运行，`attempts.jsonl` 记录各次尝试，`summary.json` 汇总进度。发出查询或目标后的失败计入本次尝试。提供匹配的验收合同可额外执行独立评分。

## 历史测试

旧闭集测试、已退役的速度门控和当时的实验说明可在 Git 历史版本 `23a7c38` 中查询。历史结果按原批次协议解释。 [论文资料](paper/README.md)
