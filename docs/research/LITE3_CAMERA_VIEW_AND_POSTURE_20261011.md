# Lite3 相机视角、机身姿态与 D435i 资料核查

日期：2026-10-11。范围：阅读公开一手资料、用户提供的手册和已有实测记录，供充电期间讨论方案；本轮没有连接硬件、发送指令、改变驱动或运行参数。本稿不构成姿态或导航运行验收。现行实机门禁见 [Lite3 交接](../LITE3_REAL_HANDOFF.md)。

## 0. 用户提供的手册实际读到了什么

[语雀感知开发手册](https://www.yuque.com/lixupeng-rquex/nwvaxd/aa70exqwrov5dewc)的正文是 51 页长图片，浏览器可读；封面为厂商署名《绝影 Lite3 感知开发手册(beta)》，V2.2.3，2025.05.06。页面由“AI机器人李工”发布，不能把上传者直接当作厂商。本次读取目录及第 6、12–23 页，按页面印刷页码引用；没有照着手册执行服务启停或运动示例。

| 章节与页码 | 资料内容 | 对当前机器的判断 |
| --- | --- | --- |
| 感知系统，第 6 页 | 深度相机通过 USB 3.0 接感知主机，感知与运动主机经网络/UDP 通信 | 支持传感器、感知计算与运动控制分层；不说明相机有俯仰电机 |
| 深度相机，第 12–14 页 | 使用 D435i，可设置分辨率、帧率；ROS 2 的 `dr_camera_launch.py` 可修改启动参数 | 可进行采集模式对照；驱动参数不是物理安装角度。手册中的库/固件版本不能当作本机已核实版本 |
| ROS 2 运动通信，第 18 页 | Twist 的 `linear.x/y` 和 `angular.z` 有效，`angular.x/y` 无效 | 与官方 Foxy 源码相符，不能通过 `angular.y` 抬头 |
| ROS 2 程序结构，第 21–22 页 | `Jetson2Motion.cpp` 接收状态并转发 `simple_cmd`/`complex_cmd` | 这些页没有定义可直接采用的 pitch 命令码、单位或限幅 |

同目录[20.04 版通信开发手册](https://www.yuque.com/lixupeng-rquex/nwvaxd/ds1u86gx4kc6vo5n)列出《绝影Lite3运动主机通讯接口(beta) V1.0.7.pdf》。点击附件转到语雀登录页，本次未读取 PDF 正文；程序姿态控制仍需该协议与本机固件的匹配证据。

## 1. 可据以讨论的结论

- **厂商提供机身俯仰能力**：LiDAR 用户手册明确区分 Move/Pose；Pose 下左摇杆改变 pitch/roll，右摇杆改变高度/yaw，并在起立后使用。来源为厂商署名的 [LiDAR 用户手册 V1.0.7-0](https://www.deeprobotics.us/wp-content/uploads/2025/08/Jueying-Lite3-LiDAR-User-Manual-CE-V1.0.7-0.pdf#page=13)，正文第 8、11、19 页（PDF 第 10、13、21 页）。该 PDF 托管在 [DEEP Robotics 官方合作伙伴下载页](https://www.deeprobotics.us/downloads/)，与厂商直接维护的 GitHub 源码分开看待。
- **现有 ROS 速度接口不能直接抬头**：官方 [Lite3_ROS 的 Foxy README](https://github.com/DeepRoboticsLab/Lite3_ROS/blob/ros2-foxy/README_ZH.md)仅定义 `linear.x/y` 和 `angular.z`，`angular.x/y` 为无效参数。[发送源码](https://github.com/DeepRoboticsLab/Lite3_ROS/blob/ros2-foxy/src/transfer/src/Jetson2Motion.cpp#L326)也只发送这三项；不能把 `Twist.angular.y` 当作机身 pitch 命令。
- **没有核实到独立相机俯仰电机/API**：官方 [Lite3 URDF](https://github.com/DeepRoboticsLab/deep_robotics_model/blob/main/Lite3/urdf/Lite3.urdf)只建模机身与四条腿，十二个可动关节均为腿关节，没有相机云台或脖子关节。模型没有完整感知附件，故它不能证明每台机器或加装件都不存在舵机；当前结论限于“公开资料未证实”，不能承诺软件单独转动 D435i。
- **提高分辨率只能补已有视野的细节**：D435i 官方 RGB 规格为 1920×1080、30 fps、rolling shutter，名义 FOV 为水平 69°、垂直 42°；深度名义 FOV 为 87°×58°，不能把深度视场当作 RGB 视场。来源：[D435i 官方产品页](https://www.realsenseai.com/products/depth-camera-d435i/)。

## 2. 姿态控制：已确认接口与缺口

| 路线 | 一手证据 | 当前可以确认的范围 |
| --- | --- | --- |
| 厂商手柄/App Pose 模式 | 上述用户手册 2.1、2.3.2、3.6 | 起立后可改机身 pitch/roll/yaw/高度；手册未给出数值俯仰限幅、速度或摇杆与角度映射 |
| `Lite3_MotionSDK` | [官方中文说明](https://github.com/DeepRoboticsLab/Lite3_MotionSDK/blob/main/README_ZH.md)、[sender.h](https://github.com/DeepRoboticsLab/Lite3_MotionSDK/blob/main/include/sender.h)、[robot_types.h](https://github.com/DeepRoboticsLab/Lite3_MotionSDK/blob/main/include/robot_types.h) | 直接控制十二个腿关节的 position/velocity/torque/kp/kd；`imu.angle_pitch` 是测量反馈。没有在这些接口中核实到高层 `set_body_pitch` 功能 |
| 官方 ROS 高层通信 `transfer` | [Jetson2Motion.cpp](https://github.com/DeepRoboticsLab/Lite3_ROS/blob/ros2-foxy/src/transfer/src/Jetson2Motion.cpp#L313) | `cmd_vel` 映射为速度码 320/325/321；`simple_cmd`/`complex_cmd` 可转发结构化消息，但该源码未解释 pitch 命令码和数值范围。能转发不等于已知正确命令 |

官方 MotionSDK 的说明还给出 SDK 指令中断约 1 秒后由底层接回控制权并进入阻尼保护的行为，以及取得控制权时的回零流程。这属于**底层 SDK 的接口语义**，不能替代本项目待验收的 100–300 ms 安全桥，也不能推定高层 Pose 模式具有同样的超时或保持机制。来源：[MotionSDK 控制流程与示例](https://github.com/DeepRoboticsLab/Lite3_MotionSDK/blob/main/README_ZH.md)。

以下内容**待核实**：匹配本机固件的 Pose 模式切换命令、pitch 指令码、角度单位与正方向、允许范围、指令频率、回中/保持/退出行为、姿态变化是否可能引起支撑脚调整。没有这些证据前，本稿不给出可执行运动命令或具体试验角度。

## 3. RGB 分辨率、内参和软件校正

Intel/RealSense 的 [D400 系列 datasheet，2023-09，表 4-2](https://www.realsenseai.com/wp-content/uploads/2023/10/Intel-RealSense-D400-Series-Datasheet-September-2023.pdf#page=81)列出 USB 3.1 Gen 1 的 RGB YUY2 模式：

| RGB 分辨率 | 表中帧率（fps） | 相对 424×240 的像素数 |
| --- | --- | ---: |
| 424×240 | 6、15、30、60 | 1.00× |
| 848×480 | 6、15、30、60 | 4.00× |
| 1280×720 | 6、15、30 | 9.06× |
| 1920×1080 | 6、15、30 | 20.38× |

倍率是按尺寸计算的采集像素/原始传输量参考，不是模型耗时倍率或识别收益。本机 [RUNBOOK 8.3](../RUNBOOK.md#83-终端-2d435i)记录当前 424×240@15 的模式与其选择原因。表中公开能力不等于本机 USB、固件和厂商 wrapper 已验证更高模式；本次没有枚举或改变实机流。

名义 69°×42°不是每一种裁剪/缩放模式的实测 FOV。官方 SDK 按流的宽高查询相应内参，见 [d400_color_sensor::get_intrinsics](https://github.com/realsenseai/librealsense/blob/master/src/ds/d400/d400-color.cpp#L442)。比较分辨率时应使用各帧配套的 `camera_info`/内参，检查是否裁剪；不能仅按宽高比例宣称视场扩大。

**软件能力的边界**：官方 [投影/内外参说明](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0)将像素与三维点的映射建立在流内参与相机间外参上；[align 源码](https://github.com/realsenseai/librealsense/blob/master/src/proc/align.cpp#L162)采用目标流尺寸和内参重投影，超出源图像边界的投影跳过，未映射输出先置零。这证明对齐不会新增 RGB 观测。

据此推导：畸变校正、画面旋转或虚拟俯仰能够重新取样已有像素，却不能恢复原图顶边外未拍到的椅背。只把图像旋转后继续用原来的内参/投影关系，会造成几何不一致；若研究虚拟视图，必须同时表达新的像素映射和有效区域。是否能改善已有像素上的分割需离线比较，不能先当作识别修复结论。

## 4. 全机姿态与相机单独移动的几何区别

以下为刚体变换推导，依据上述 [RealSense 外参定义](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0#extrinsic-camera-parameters)，并非本机新验收：

| 改变方式 | 对雷达—RGB 外参的影响 | 对本项目的含义 |
| --- | --- | --- |
| 雷达和 D435i 固定在同一刚性机身上，整机改变 pitch/高度 | 两者相对位置和方向不变，刚性外参原则上不变 | 世界中的观测姿态改变；仍需正确的每帧世界姿态、TF 和同步，以及运动投影验证 |
| 相机单独转动、重新装角度或换支架高度 | 雷达—RGB 相对变换改变 | 原外参不可直接沿用；固定新安装需重新标定，关节式机构需已标定且按时间发布的动态变换 |
| 仅改变 RGB 流分辨率或做图像变换 | 物理外参不因分辨率本身改变，但像素内参/映射可改变 | 配套内参和几何处理须一致；不等于安装或运动已经验证 |

若以“向下俯角”为正，图像上边缘相对水平的仰角近似为 `atan(cy/fy) − 相机向下俯角`。名义垂直视场 42°、主点居中时半角约 21°；例如向下 25°时，上边缘仍约低于水平 4°。这是说明盲区的假设例子，不是本机实测角度。当前实际安装角度和椅背高度/距离未在本稿测量，不能据此选定调整量。

## 5. 结合当前算法与实测的判断

本机完整记录保存在 [最新全链实验 README](/home/yk/ws/lite3_offline_runs/lite3_live_indoor_fusion_20260926T203110/README.md)。以下均是之前的实测，本轮充电期间没有新采样：

- `full_chain_20261011T151702_result.json` 真实完成 chair 候选、接近点及 Nav2 `ComputePathToPose`，路径 108 点、2.699839 m；当时原始雷达/LIO 约 6.86 Hz，未满足完整检查门限，故整体仍失败。[同帧叠图](/home/yk/ws/lite3_offline_runs/lite3_live_indoor_fusion_20260926T203110/full_chain_20261011T151702_camera_and_posterior.png)中的 chair 色块主要在画面左侧，中央折叠椅未明显分成 chair；候选是否对应用户摆放的同一把椅子及几何精度未验收，需要人工核对。
- `full_chain_20261011T155034_result.json` 的原始雷达 9.866 Hz、LIO 9.999 Hz、IMU 200 Hz、RGB 14.749 Hz、完整后验 4.266 Hz、世界语义输出 3.483 Hz；源图同帧配对 100%，UDP 缓冲错误增量 0。历史 TF 变换 227 次、IMU 匹配 248/缺失 0，五进程正常退出。它证明该窗口的数据和融合检查通过，仍不证明运动时序或几何精度。
- 最新保存帧 chair argmax 像素为 0，三维查询没有候选，未请求规划。保存图像主要为地面与家具局部。视野截断和模型对局部外观的泛化都是应调查的因素；没有标注真值或匹配视角对照，不能把全部失败唯一归因于相机朝下。

当前 [Indoor-7 类别定义](../../semantic_mapping/runtime/semantic_profile.py)已把 `chair`、`armchair`、`swivel chair` 合并，不能仅增加这些同义标签就声称修复。当前 [SegFormer 节点](../../semantic_mapping/runtime/segformer_node.py)使用模型图像处理器；最新实测日志记载 RGB 转入 512×512。提高采集分辨率并不会自动提高模型输入尺寸，因此收益需要比较，不能先承诺。

## 6. 建议的最小后续工作

以用户确认的原厂下俯安装为现场约束，先做可区分原因的识别检查，再选择姿态或安装路线：

1. **先利用已有图像检查局部椅子识别**：对出现候选与未出现候选的保留同帧图像标出实际椅子区域，比较二维完整后验、对应雷达投影和三维支持。局部外观也可能被识别；“整把椅子都入镜”不是算法的硬性条件。需要区分图外信息缺失、图内识别不足以及二维有支持但三维不足。
2. **充电结束后的采集模式对照**：固定场景、安装、姿态与模型，对比当前 424×240@15 与本机实际支持的 848×480@15。记录每种模式的 CameraInfo、同帧图像、目标区域后验、三维支持与流频率；若内参显示视野没有扩大、识别也无改善，就停止这条路线。原始 RGB 像素量增加 4 倍，不能省略全链吞吐检查。该对照尚未执行。
3. **视场确实挡住所需目标信息时**：厂商 Pose 模式可作为由操作者控制的整机姿态比较路线，充电结束后按产品手册与现场条件另行安排；不能套用 Gazebo 的 CHAMP pitch 命令或假定数值角度/符号。先查看新视野，再固定姿态做全链检查；运动阶段的投影验收仍单独进行。程序自动控制需先取得本机匹配协议。
4. **长期识别适配与安装取舍**：若现有视野的椅面/椅腿仍不足以形成稳定支持，可比较适合局部家具的模型或采集本机视角数据微调；这是待验证选择，应保留完整后验与实际三维支持的检查。单独上仰 D435i 则改变外参，须先核对支架条件并重新标定。外参矩阵只改变投影关系，无法改变物理镜头视野。
5. **同一轮完成终点验收**：在数据频率满足现有门限的同时，验证指定目标的二维支持、三维候选、有效接近点和实际 Nav2 规划，记录路径终点与未知区域。当前最强的路径证据与最佳传输配置发生在不同运行，尚无全部同时通过的一轮。

本稿没有解除 `projection_calibration_verified=false`、`goal_bridge_enabled=false` 或 `MOTION_READY=NO`。本轮未运行构建、模型对照或硬件检查；只完成资料、已有记录与文档核查。
