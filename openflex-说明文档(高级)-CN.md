# OpenFlex 开源轮臂人形机器人使用说明书（高级篇）

[English](./openflex-documentation(Advanced).md) | 中文

---

> 本文档为 OpenFlex 机器人系统的高级使用说明，覆盖传感器系统、建图、定位、导航、全身 VLA 大模型数据采集/训练/推理，以及核心算法技术细节与论文依据。基于 ROS 2 Humble 平台，整机由四轮独立转向全向底盘 + 升降台 + 双 7 自由度机械臂 + 2 自由度头部 + RTAB-Map 建图与 Nav2 导航 + VR 遥操作 + LeRobot VLA 等子系统组成。

---

## 目录

- [第一章 传感器系统](#第一章-传感器系统)
  - [1.1 部署配置](#11-部署配置)
  - [1.2 单独检查传感器](#12-单独检查传感器)
- [第二章 建图](#第二章-建图)
  - [2.1 在控制中心建图](#21-在控制中心建图)
  - [2.2 在终端建图](#22-在终端建图)
  - [2.3 编辑并导出地图](#23-编辑并导出地图)
- [第三章 定位](#第三章-定位)
  - [3.1 传感器模式](#31-传感器模式)
  - [3.2 里程计与 TF](#32-里程计与-tf)
  - [3.3 检查定位](#33-检查定位)
- [第四章 导航](#第四章-导航)
  - [4.1 启动导航](#41-启动导航)
  - [4.2 在 RViz 发送目标](#42-在-rviz-发送目标)
  - [4.3 Nav2 配置与排查](#43-nav2-配置与排查)
- [第五章 全身VLA大模型VR数据采集、训练与推理](#第五章-全身vla大模型vr数据采集训练与推理)
  - [5.1 全身 VLA 快速开始](#51-全身-vla-快速开始)
  - [5.2 LeRobot 接入与全身采集目标](#52-lerobot-接入与全身采集目标)
  - [5.3 OpenFlex 全身数据 Schema](#53-openflex-全身数据-schema)
  - [5.4 底盘观测与动作参考对比](#54-底盘观测与动作参考对比)
  - [5.5 Follower（Robot）实现](#55-followerrobot实现)
  - [5.6 Teleoperator（Leader）实现](#56-teleoperatorleader实现)
  - [5.7 全身数据录制流程](#57-全身数据录制流程)
  - [5.8 数据质量检查与标定要求](#58-数据质量检查与标定要求)
  - [5.9 训练流程（lerobot-train）](#59-训练流程lerobot-train)
  - [5.10 推理与部署](#510-推理与部署)
  - [5.11 长程任务分层与渐进启用](#511-长程任务分层与渐进启用)
- [附录 核心算法技术细节与论文依据](#附录-核心算法技术细节与论文依据)
  - [A.1 算法索引与项目实现位置](#a1-算法索引与项目实现位置)
  - [A.2 四转四驱舵轮运动学与里程计](#a2-四转四驱舵轮运动学与里程计)
  - [A.3 RTAB-Map 建图与重定位](#a3-rtab-map-建图与重定位)
  - [A.4 融合里程计与定位修正](#a4-融合里程计与定位修正)
  - [A.5 SE(2) 规划与 MPPI 控制](#a5-se2-规划与-mppi-控制)
  - [A.6 VR 遥操作、双臂 IK 与安全限幅](#a6-vr-遥操作双臂-ik-与安全限幅)
  - [A.7 CANopen/CiA402 升降台控制与回零](#a7-canopencia402-升降台控制与回零)
  - [A.8 LeRobot VLA 策略、ACT、Diffusion Policy 与 VLA 模型](#a8-lerobot-vla-策略actdiffusion-policy-与-vla-模型)
  - [A.9 参考论文与标准清单](#a9-参考论文与标准清单)

---

## 第一章 传感器系统

### 1.1 部署配置

默认建图使用 Livox MID-360、雷达内置 IMU 和底盘 RealSense RGB-D 相机。在控制中心的 **部署中心** 打开 **雷达配置** 和 **相机配置**，保存以下参数。

| 配置文件 | 导航读取的字段 |
| --- | --- |
| `~/.openflex/lidar_config.yaml` | `host_network.ip`、`lidars.mid360.device_ip` |
| `~/.openflex/cameras_config.yaml` | `cameras.base.serial_no` |

`openflex_rtabmap` 启动时会在 `$ROS_HOME/openflex_rtabmap/` 生成 Livox 驱动使用的 JSON。未设置 `ROS_HOME` 时，使用 `~/.ros/openflex_rtabmap/`。修改设备配置后，重启对应的 launch。[配置索引](https://github.com/OpenFleX-Wheeled-Humanoid/openflex_rtabmap/blob/v1.0_basic/config/README_ZH.md)列出了包内的传感器和导航参数。

### 1.2 单独检查传感器

在已编译的工作空间根目录加载 ROS 2 和工作空间环境。后续章节的终端命令共用下面的地图变量。每次新建地图时换一个 `MAP_ID`。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
MAPS_ROOT="$(dirname "$PWD")/openflex_maps"
MAP_ID=map_cli_01
```

单独启动传感器时禁用底盘控制器。只检查雷达时，将 `start_camera` 设为 `false`。

```bash
ros2 launch openflex_rtabmap hardware.launch.py \
  start_base:=false start_livox:=true start_camera:=true
```

另开一个终端并加载相同的 ROS 环境，逐条检查话题频率。每条命令查看完后按 **Ctrl+C**，再运行下一条。

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /camera/d435/color/image_raw
ros2 topic hz /camera/d435/aligned_depth_to_color/image_raw
```

建图和导航会启动所需设备，开始前先停止独立传感器进程。也可以在控制中心的 **传感器** 页面单独查看。

## 第二章 建图

### 2.1 在控制中心建图

1. 启用底盘 CAN 接口，停止正在运行的整机控制、遥操作和传感器预览。
2. 打开 **导航**，点击 **＋** 创建地图文件夹，选中地图后点击 **建图**。
3. 在 RViz 用 **Swerve Base Control** 低速驾驶底盘，覆盖需要建图的区域。完成后回到控制中心点击 **停止**，等待地图预览。

### 2.2 在终端建图

沿用 §1.2 设置的变量，在终端启动建图，再到 RViz 驾驶底盘。完成后按 **Ctrl+C**，等待进程退出并关闭数据库。

```bash
ros2 launch openflex_rtabmap mapping.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID"
```

建图时，激光 ICP 里程计使用 IMU 稳定坐标系提供运动初值。RTAB-Map 使用里程计、过滤后的点云和 RGB-D 输入建图。参数位于本包的 `config/mapping/rtabmap_mapping.yaml` 和 `config/mapping/mapping_cloud_validator.yaml`。

### 2.3 编辑并导出地图

在控制中心选中地图后点击 **编辑**，拖动鼠标标记禁行区域。仅对确认无障碍的区域使用 **橡皮擦**，用 **Ctrl+Z** 撤销上一笔。编辑状态下点击 **导出**，等待完成提示。即使没有加标注，新地图也要导出一次。

在终端导出前先停止建图，并确认当前 ROS 环境能找到 `rtabmap-export`。通过终端建立的地图也可以回到控制中心标注和导出。

```bash
ros2 launch openflex_rtabmap tools.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" tool:=export
```

上述命令和控制中心共用工作空间旁边的 `openflex_maps`。主要文件如下，`navigation/` 下的校核版地图由控制中心导出生成。

```text
openflex_maps/<map_id>/
├── <map_id>.db
├── export/
│   ├── <map_id>.yaml
│   └── <map_id>.pgm
└── navigation/
    ├── <map_id>_checked.yaml
    └── <map_id>_checked.pgm
```

保留原始地图数据库。RTAB-Map 重定位读取 `.db`，Nav2 读取栅格地图的 YAML 和 PGM。有校核版地图时，导航优先使用校核版。手动编辑地图后，可用 `map_yaml:=/absolute/path/to/edited.yaml` 指定二维地图。保留原图的尺寸、分辨率和原点，并让 YAML 的 `image` 指向编辑后的图像。

如需离线查看保存的数据库，在同一个 ROS 环境中运行：

```bash
ros2 launch openflex_rtabmap tools.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" tool:=viewer
```

## 第三章 定位

### 3.1 传感器模式

| 模式 | 如何使用已保存的地图 |
| --- | --- |
| **相机模式**（`sensor_mode:=camera`） | 用 RGB-D 特征在数据库中查找候选位置，再用 Livox ICP 验证。 |
| **雷达模式**（`sensor_mode:=lidar`） | 使用 Livox 点云配准，底盘相机保持关闭。 |

在控制中心的 **导航** 页面选模式，也可以用 `navigation.launch.py` 的参数指定。

### 3.2 里程计与 TF

默认导航配置下，EKF 融合轮速里程计和 IMU，发布 `/odom_fused` 和 `odom → base_link`。RTAB-Map 把当前观测与保存的数据库匹配，`map_odom_smoother` 根据 RTAB-Map 的估计发布 `map → odom`。底盘到传感器的变换由机器人模型提供。定位监测节点通过 `/rtabmap/localization_state` 报告跟踪状态。

### 3.3 检查定位

启动导航后，先在 RViz 确认机器人位置和朝向与地图一致，再发送目标。需要单独检查雷达定位时，先停止导航，再运行以下命令。此入口只启动定位所需的链路。

```bash
ros2 launch openflex_rtabmap localization.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID"
```

另开已加载环境的终端，逐条检查定位状态、融合里程计和 TF。位姿有偏差时，检查地图编号、对应数据库和雷达数据。相机模式还需检查 RGB 与深度图像。

```bash
ros2 topic echo /rtabmap/localization_state
ros2 topic hz /odom_fused
ros2 run tf2_ros tf2_echo map base_link
```

## 第四章 导航

### 4.1 启动导航

在控制中心选中已导出的地图，选择传感器和运动模式，点击 **开启导航**。也可以在终端启动同一张地图：

```bash
ros2 launch openflex_rtabmap navigation.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" \
  sensor_mode:=camera motion_mode:=omni exit_with_rviz:=true
```

`motion_mode:=omni` 对应全向模式，`motion_mode:=heading_forward` 对应朝前模式，底盘通常沿路线方向行驶。`sensor_mode:=lidar` 对应纯雷达重定位。使用 `exit_with_rviz:=true` 时，关闭 RViz 会结束 launch。终端也可按 **Ctrl+C** 结束。在控制中心则点击 **停止**。

### 4.2 在 RViz 发送目标

- **Single Goal** 模式下，用 **Nav2 Goal** 设定目标位置和朝向后立即开始导航。
- **Waypoints** 和 **Through Poses** 模式下，用 **Nav2 Goal** 按顺序添加目标，再点击 **Start Route**。
- **Pause** 和 **Resume** 用于暂停和继续任务。**Cancel** 保留目标以便重试。**Reset** 清空目标，定位和 Nav2 继续运行。

### 4.3 Nav2 配置与排查

| 组件 | 配置与作用 |
| --- | --- |
| 全局规划与局部控制 | `nav2_mppi.yaml` 配置 SE(2) 规划器和 MPPI 控制器。`nav2_heading_forward.yaml` 提供朝前模式的覆盖参数。 |
| 栅格地图与代价地图 | Nav2 使用导出的地图作为静态地图，并叠加实时障碍信息。全局和局部代价地图都使用 `robot_footprint.yaml` 定义的碰撞轮廓。 |
| 速度指令 | 导航和手动指令经过仲裁、对应的平滑和安全检查。底盘接收 `/rtabmap/cmd_vel_final`。 |
| 碰撞监测 | 导航默认启用 Collision Monitor，使用点云和配置的停止区、减速区。 |
| 行为树 | `navigate_to_pose_replan_on_invalid.xml` 用于单目标。`navigate_through_poses.xml` 用于 **Through Poses**。 |

路线失败时，先在 RViz 检查位姿和地图，再查看全局路径、两张代价地图及目标是否可通行。已有路径但底盘不动时，检查定位状态和底盘最终速度指令，判断问题出在定位、指令链路还是底盘。配置文件见[配置索引](https://github.com/OpenFleX-Wheeled-Humanoid/openflex_rtabmap/blob/v1.0_basic/config/README_ZH.md)。

---

## 第五章 全身VLA大模型VR数据采集、训练与推理

### 5.1 全身 VLA 快速开始

本节用于快速跑通 OpenFlex 的全身 VLA 数据采集与推理链路。VLA 不建议直接学习长距离导航；推荐让 openflex_rtabmap 的 Nav2 导航 负责长程移动和避障，VLA 主要学习到位后的底盘微调、升降、头部观察和双臂操作。

注意：VLA 数据采集、训练与推理属于可选扩展模块，当前 OpenFlex 基础源码包不包含 `openflex_vla` 实现。下面涉及 `<openflex_vla_package>` 的命令需要在安装对应 VLA 扩展包后，替换为该扩展包实际提供的 ROS 包名。

#### 5.1.1 启动全身硬件、SLAM 与相机

```bash
cd ~/openflex_all/openflex_ws
source install/setup.bash

ros2 launch <openflex_vla_package> wholebody_vla_record.launch.py
```

全身硬件、传感器和里程计由 VLA 扩展的 launch 启动。本章后续的 FAST-LIO2 和相关话题以使用该里程计的采集配置为例。请按已安装的 VLA 扩展版本确认里程计来源和话题。

#### 5.1.2 启动 VR 遥操作

```bash
ros2 launch openarmx_integrated_bringup integrated_vr_teleop.launch.py
```

采集底盘数据时建议降低 VR 底盘速度：

```bash
ros2 launch openarmx_integrated_bringup integrated_vr_teleop.launch.py \
  vr_max_linear_speed:=0.2 \
  vr_boost_linear_speed:=0.35 \
  vr_max_angular_speed:=0.5 \
  vr_linear_expo:=2.0 \
  vr_angular_expo:=2.5
```

#### 5.1.3 录制数据集

```bash
python3 scripts/lerobot_record_openflex.py \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --robot.ros2.enable_base=true \
  --robot.ros2.enable_head=true \
  --robot.ros2.enable_lift=true \
  --robot.ros2.odom_topic=/fastlio2/lio_odom \
  --robot.ros2.base_action_mode=pose \
  --robot.ros2.base_path_coordinate_mode=episode_local \
  --teleop.type=openarmx_leader_ros2 \
  --teleop.ros2.enable_base=true \
  --teleop.ros2.enable_head=true \
  --teleop.ros2.enable_lift=true \
  --teleop.ros2.odom_topic=/fastlio2/lio_odom \
  --teleop.ros2.base_action_mode=pose \
  --teleop.ros2.base_path_coordinate_mode=episode_local \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp \
  --dataset.num_episodes=50 \
  --dataset.fps=15 \
  --dataset.episode_time_s=60 \
  --dataset.reset_time_s=10 \
  --dataset.single_task="Walk to the table and pick up the cup"
```

#### 5.1.4 推理部署注意事项

推理前必须关闭 VR 遥操作，保留整机 bringup、FAST-LIO2 odom 和相机。默认 `pose/trajectory` 模式下，策略输出底盘未来位姿或轨迹，Follower 发布 `/vla/base_path`，底盘 path 跟踪链路生成实际 `/cmd_vel`。

---
### 5.2 LeRobot 接入与全身采集目标

OpenFlex 的 VLA 数据链路采用 LeRobot 的 `Robot/Follower` 与 `Teleoperator/Leader` 抽象。采集时机器人由 VR 遥操作真实闭环控制，LeRobot 只记录观测和示教动作；推理时再把训练出的 action 写回 ROS2 控制话题。

```text
VR 遥操作节点
  ├── /left_forward_position_controller/commands   -> 左臂 action 标签
  ├── /right_forward_position_controller/commands  -> 右臂 action 标签
  ├── /head_forward_position_controller/commands   -> 头部 action 标签
  ├── /velocity_controller/commands                -> 升降台 action 标签
  └── /cmd_vel                                     -> 底盘示教速度
```

**实现位置：**

| 角色 | 路径 | 作用 |
|---|---|---|
| Follower / Robot | `external openflex_vla package/lerobot_robot_openflex_follower_ros2/` | 读取观测，推理时发送动作 |
| Leader / Teleoperator | `external openflex_vla package/lerobot_teleoperator_openflex_leader_ros2/` | 读取 VR 控制命令并生成 action 标签 |
| 全身采集 launch | `external openflex_vla package: launch/wholebody_vla_record.launch.py` | 整机硬件、FAST-LIO2 odom、相机 |
| 本地录制脚本 | `scripts/lerobot_record_openflex.py` | 校验底盘 schema，episode 开始重置相对 odom |
| 推理脚本 | `scripts/lerobot-infer-openflex.py` | 加载策略并调用 Follower `send_action()` |

---

### 5.3 OpenFlex 全身数据 Schema

全身模式打开 `enable_base=True, enable_head=True, enable_lift=True`。默认底盘 action 模式为 `base_action_mode=pose`，坐标语义为 `base_path_coordinate_mode=episode_local`。

#### 5.3.1 Observation（26 个标量 + 4 路 RGB）

| 维度 | Key | 来源 | 说明 |
|---|---|---|---|
| 8 | `openarmx_left_joint{1..7}.pos` + `openarmx_left_finger_joint1.pos` | `/joint_states` | 左臂 7 关节 + 夹爪 |
| 8 | `openarmx_right_joint{1..7}.pos` + `openarmx_right_finger_joint1.pos` | `/joint_states` | 右臂 7 关节 + 夹爪 |
| 2 | `openarmx_head_yaw_joint.pos`, `openarmx_head_pitch_joint.pos` | `/joint_states` | 头部 yaw / pitch |
| 2 | `lift_joint.pos`, `lift_joint.vel` | `/joint_states` | 升降台位置与速度 |
| 3 | `x.vel`, `y.vel`, `theta.vel` | `/fastlio2/lio_odom.twist` | 底盘机体系速度 |
| 3 | `odom_x`, `odom_y`, `odom_theta` | `/fastlio2/lio_odom.pose` | episode-local 位姿 |
| 4 张图 | `right_wrist`, `left_wrist`, `head`, `base` | ROS2 CompressedImage | RGB 图像 |

相机默认配置：

| Key | 话题 | 分辨率 | 帧率 |
|---|---|---|---|
| `right_wrist` | `/cam_right/color/image/compressed` | 320x240 | 15 Hz |
| `left_wrist` | `/cam_left/color/image/compressed` | 320x240 | 15 Hz |
| `head` | `/cam_head/color/image/compressed` | 640x480 | 15 Hz |
| `base` | `/cam_base/color/image/compressed` | 320x240 | 15 Hz |

#### 5.3.2 Action（底盘三种模式）

双臂、头部、升降台 action 在三种底盘模式下保持一致：

| 维度 | Key | 来源话题 | 控制语义 |
|---|---|---|---|
| 8 | 左臂各 `*.pos` | `/left_forward_position_controller/commands` | 左臂关节目标位置 |
| 8 | 右臂各 `*.pos` | `/right_forward_position_controller/commands` | 右臂关节目标位置 |
| 2 | 头部各 `*.pos` | `/head_forward_position_controller/commands` | 头部 yaw / pitch |
| 1 | `lift_joint.vel` | `/velocity_controller/commands` | 升降台速度命令 |

底盘 action 由 `base_action_mode` 决定：

| 模式 | 底盘 key | 总 action 维度 | 推理时执行方式 |
|---|---|---:|---|
| `pose`（默认） | `base_target_x/y/theta` | 22 | 发布 `/vla/base_path` |
| `trajectory` | `base_path_00~07_x/y/theta` | 43 | 发布 8 点 Path |
| `twist` | `base_vx/vy/wz` | 22 | 直接发布 `/cmd_vel` |

#### 5.3.3 Schema 一致性约束

| 字段 | 要求 |
|---|---|
| `odom_topic` | 两侧一致，默认 `/fastlio2/lio_odom` |
| `base_action_mode` | 两侧一致，默认 `pose` |
| `base_trajectory_points` | 两侧一致，默认 8 |
| `base_path_coordinate_mode` | 两侧一致，默认 `episode_local` |

---
### 5.4 底盘观测与动作参考对比

主流移动操作/VLA 数据集很少直接学习轮速、轮矩或电机电流，通常把底盘抽象为 base/chassis twist、相对位姿增量或短时轨迹。

| 数据集/项目 | 底盘 observation | 底盘 action |
|---|---|---|
| Galaxea Open-World / G0 | chassis state、velocities、IMU | chassis velocities (6D twist) |
| AgiBot World Alpha | robot position、orientation | robot velocity `[vx, wz]` |
| RoboChallenge ICRA WBC | robot position、orientation | 6 维 mobile base command |
| Mobile ALOHA | 图像与双臂关节 | 14D ALOHA + base linear/angular |
| RT-1 | 视觉历史和语言 | 3D base movement `x,y,yaw` |

**对 OpenFlex 的设计决策：**

1. **不采集轮速作为 VLA 主输入。** 底盘是四转四驱，底层控制器细节不应暴露给策略。
2. **保留速度观测。** `x.vel/y.vel/theta.vel` 反映底盘运动状态。
3. **加入 episode-local pose。** 每条 episode 重置局部原点，避免全局漂移。
4. **默认 action 选 `pose`。** 策略学习"下一步到哪里"，推理时由底盘闭环执行。
5. **长程导航仍交给 Nav2。** VLA 集中在到位后的底盘微调和双臂操作。

---

### 5.5 Follower（Robot）实现

**注册名：** `openflex_follower_ros2`，兼容别名 `openarmx_follower_ros2`。

```python
robot_config = OpenFlexFollowerRos2Config(
    skip_send_action=True,
    relative_odom=True,
    ros2=OpenFlexRos2InterfaceConfig(
        enable_base=True,
        enable_head=True,
        enable_lift=True,
        odom_topic="/fastlio2/lio_odom",
        base_action_mode="pose",
        base_path_coordinate_mode="episode_local",
        base_path_topic="/vla/base_path",
        base_path_frame_id="odom",
    ),
)
```

| 参数 | 默认值 | 说明 |
|---|---|---|
| `skip_send_action` | `True` | 录制时只读观测，不向机器人发命令 |
| `relative_odom` | `True` | 每个 episode 使用局部 odom 原点 |
| `odom_wait_timeout_s` | 5.0 | 等待 odom 话题超时 |
| `base_action_mode` | `pose` | 推理时把底盘 action 转成 `/vla/base_path` |

---

### 5.6 Teleoperator（Leader）实现

**注册名：** `openflex_leader_ros2`，兼容别名 `openarmx_leader_ros2`。

| 订阅话题 | 消息类型 | 写入 action |
|---|---|---|
| `/left_forward_position_controller/commands` | Float64MultiArray | 左臂 8 维 |
| `/right_forward_position_controller/commands` | Float64MultiArray | 右臂 8 维 |
| `/head_forward_position_controller/commands` | Float64MultiArray | 头部 2 维 |
| `/velocity_controller/commands` | Float64MultiArray | 升降台 |
| `/cmd_vel` | Twist | 底盘 action |
| `/fastlio2/lio_odom` | Odometry | 积分 episode-local 目标 |

---

### 5.7 全身数据录制流程

#### 5.7.1 录制前检查

```bash
ros2 topic hz /joint_states
ros2 topic hz /fastlio2/lio_odom
ros2 topic hz /cmd_vel
ros2 topic hz /cam_left/color/image/compressed
ros2 topic hz /cam_right/color/image/compressed
ros2 topic hz /cam_head/color/image/compressed
ros2 topic hz /cam_base/color/image/compressed
```

#### 5.7.2 数据规模建议

| 阶段 | 数据量 | 内容 |
|---|---:|---|
| Pipeline 验证 | 5~10 episodes | 仅双臂，确认 schema |
| 固定站位全身操作 | 50~100 episodes | 底盘小幅对位、升降、双臂抓取 |
| 短程移动操作 | 100~300 episodes | 1~3 m 移动后对位和操作 |
| 多场景泛化 | 300+ episodes | 不同桌面、高度、物体、光照 |

---
### 5.8 数据质量检查与标定要求

| 检查项 | 要求 | 原因 |
|---|---|---|
| 相机时间与帧率 | 4 路图像稳定接近 15 Hz | 避免 action 与视觉错位 |
| `/fastlio2/lio_odom` | pose/twist 连续，无明显跳变 | 底盘 pose action 和 observation 都依赖该源 |
| episode reset | 每条 episode 开头 `odom_x/y/theta` 接近 0 | 保证局部坐标语义一致 |
| VR 命令话题 | 控制时有频率，松手后归零 | 防止记录 stale action |
| 任务语言 | 同一任务使用稳定、具体的自然语言 | 便于 VLA 训练语言条件 |

常见故障：

| 现象 | 原因 | 处理 |
|---|---|---|
| `Odom not available yet` | FAST-LIO2 未启动 | 检查 `/fastlio2/lio_odom` |
| action 维度不一致 | `enable_*` 或 `base_action_mode` 不一致 | 使用同一组参数 |
| 升降动作全 0 | `/velocity_controller/commands` 未发布 | 先启动 VR 升降节点 |
| 图像丢帧 | USB/网络带宽不足 | 降低 fps 或减少相机 |
| 推理时底盘不动 | 默认发布 `/vla/base_path` | 确认 path 跟踪节点订阅该话题 |

---

### 5.9 训练流程（lerobot-train）

| 策略 | 数据规模 | 适用阶段 | 技术特点 |
|---|---:|---|---|
| ACT | 50~200 episodes | 首个全身 baseline | 预测未来 action chunk，训练快 |
| Diffusion Policy | 100~500 episodes | 多解抓取和对位 | 条件扩散去噪，多模态动作 |
| SmolVLA / OpenVLA / pi0 | 500+ episodes | 语言条件泛化 | 视觉-语言-动作统一建模 |

ACT 示例：

```bash
lerobot-train \
  --policy.type=act \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp \
  --output_dir=outputs/train/act_openflex_wholebody \
  --job_name=act_openflex_wholebody \
  --policy.device=cuda \
  --batch_size=8 \
  --steps=100000 \
  --save_freq=5000 \
  --eval_freq=0 \
  --log_freq=200
```

训练时不手工写死输入输出维度，LeRobot 会从 dataset metadata 推断。如果切换 `base_action_mode`，必须重新采集或转换数据集。

---

### 5.10 推理与部署

推理前必须关闭 VR 遥操作，保留整机 bringup、FAST-LIO2 odom 和相机。Follower 设置 `skip_send_action=False`。

```python
from lerobot.policies.factory import make_policy
from lerobot_robot_openflex_follower_ros2.robot_bridge import OpenFlexFollowerRos2
from lerobot_robot_openflex_follower_ros2.config import (
    OpenFlexFollowerRos2Config, OpenFlexRos2InterfaceConfig,
)

robot = OpenFlexFollowerRos2(OpenFlexFollowerRos2Config(
    skip_send_action=False,
    relative_odom=True,
    ros2=OpenFlexRos2InterfaceConfig(
        enable_base=True,
        enable_head=True,
        enable_lift=True,
        odom_topic="/fastlio2/lio_odom",
        base_action_mode="pose",
        base_path_coordinate_mode="episode_local",
    ),
))
robot.connect()
policy = make_policy(...)

while True:
    obs = robot.get_observation()
    obs["task"] = "Walk to the table and pick up the cup"
    action = policy.select_action(obs)
    robot.send_action(action)
```

---

### 5.11 长程任务分层与渐进启用

推荐分层架构：

```text
语言任务
  -> 高层任务规划：选择目标区域和子任务
  -> openflex_rtabmap 的 Nav2 导航：长程导航、避障、全局路径
  -> VLA：到位后的底盘微调、升降、头部观察、双臂操作
  -> ros2_control：关节、电机、舵轮底层闭环
```

渐进式启用：

| 阶段 | 功能 | 通过标准 |
|---|---|---|
| Phase 0 | 仅双臂 | 5~10 条 episode 可训练并 replay |
| Phase 1 | +头部 | 头部 action/obs 维度稳定 |
| Phase 2 | +升降 | 升降速度标签与实际运动一致 |
| Phase 3 | +底盘 `pose` | episode-local odom 归零正确 |
| Phase 4 | `trajectory` 或 Nav2+VLA | 短程路径可复现 |

---
## 附录 核心算法技术细节与论文依据

本附录按"项目中实际使用的算法模块"整理技术细节，给出项目实现位置、核心数学模型、工程策略和参考论文/标准。

### A.1 算法索引与项目实现位置

| 算法/机制 | 用途 | 当前实现位置 | 参考依据 |
|---|---|---|---|
| 四转四驱舵轮 IK/FK | `/cmd_vel` 到四个转向角和轮速 | `src/openflex_chassis/motion_control_layer/swerve_controller/src/swerve_drive_kinematics.cpp` | Muir & Neuman 1987 |
| 二阶中点法里程计 | 由 FK 速度积分 `odom` | `src/openflex_chassis/motion_control_layer/swerve_controller/src/swerve_drive_odometry.cpp` | 数值积分标准方法 |
| RTAB-Map 建图与重定位 | 建图、回环检测、数据库保存与匹配 | `launch/mapping.launch.py`、`config/localization/` | RTAB-Map |
| EKF 与定位修正 | 融合轮速和 IMU，校验并平滑定位修正 | `config/localization/ekf_navigation.yaml`、`openflex_rtabmap/map_odom_smoother.py` | robot_localization |
| SE(2) 规划与 MPPI | 为全向底盘规划路径并生成速度指令 | `src/openflex_se2_planner/`、`src/openflex_mppi_controller/` | Nav2 |
| VR 双臂 IK | Pico 6DoF → 双臂关节 | `src/openflex_armx/openarmx_teleop_vr/` | Pinocchio; DLS IK |
| CANopen/CiA402 | 升降台驱动 | `src/openflex_lift_slide/lift_slide_driver/` | CiA 301; CiA 402 |
| LeRobot/ACT/VLA | 全身数据采集与推理 | `external openflex_vla package/` | ACT; Diffusion Policy; OpenVLA; pi0 |

---
### A.2 四转四驱舵轮运动学与里程计

**项目实现：**
- `src/openflex_chassis/motion_control_layer/swerve_controller/src/swerve_drive_kinematics.cpp`
- `src/openflex_chassis/motion_control_layer/swerve_controller/src/swerve_drive_controller.cpp`

设底盘速度为车体系 `v = [vx, vy, omega]^T`，第 `i` 个舵轮模块安装坐标 `(x_i, y_i)`。刚体平面运动给出模块接地点速度：

```text
vx_i = vx - omega * y_i
vy_i = vy + omega * x_i
```

逆运动学矩阵：

```text
[vx_i]   [1  0  -y_i] [vx   ]
[vy_i] = [0  1   x_i] [vy   ]
                         [omega]
```

模块目标轮速和转向角：

```text
speed_i = sqrt(vx_i^2 + vy_i^2)
angle_i = atan2(vy_i, vx_i)
```

当前项目参数：

| 模块 | `(x_i, y_i)` m | 转向限位 | 轮半径 |
|---|---|---|---|
| FL | `(0.21, 0.26)` | `[-1.5708, 1.5708]` rad | 0.075 m |
| FR | `(0.21, -0.26)` | `[-1.5708, 1.5708]` rad | 0.075 m |
| BL | `(-0.21, 0.26)` | `[-1.5708, 1.5708]` rad | 0.075 m |
| BR | `(-0.21, -0.26)` | `[-1.5708, 1.5708]` rad | 0.075 m |

正运动学使用 Moore-Penrose 伪逆：

```text
v_chassis = (A^T A)^-1 A^T b
```

**转向优化：** 比较正向/反向两个候选，选择代价小者：

```text
正向: angle = target, speed = +speed
反向: angle = target + pi, speed = -speed
cost = abs(delta_angle) + 2.0 * clamp_error
```

**里程计积分：** 使用二阶中点法：

```text
delta_heading = omega * dt
mid_heading = heading + delta_heading / 2
x += (vx*cos(mid_heading) - vy*sin(mid_heading)) * dt
y += (vx*sin(mid_heading) + vy*cos(mid_heading)) * dt
heading += delta_heading
```

**参考论文：**
- Muir, P. F., Neuman, C. P. "Kinematic Modeling for Feedback Control of an Omnidirectional Wheeled Mobile Robot." ICRA, 1987.
- Campion, G., Bastin, G., D'Andrea-Novel, B. "Structural Properties and Classification of Kinematic and Dynamic Models of Wheeled Mobile Robots." IEEE T-RA, 1996.

---

### A.3 RTAB-Map 建图与重定位

建图时，RTAB-Map 结合里程计和传感器观测维护地图。定位时读取同一份数据库，将当前观测匹配到已保存的地图。相机模式用 RGB-D 特征查找候选，再用 Livox ICP 检验。雷达模式仅使用点云配准。

### A.4 融合里程计与定位修正

导航时通过 EKF 融合轮速里程计和 IMU。默认链路中，`map_odom_smoother` 会结合融合里程计检查 RTAB-Map 的定位修正，并平滑发布 `map → odom`。

### A.5 SE(2) 规划与 MPPI 控制

SE(2) 规划器在平面位置与航向组成的状态空间中搜索路径。MPPI 控制器评估候选运动序列，并生成舵轮底盘的速度指令。全向模式允许沿侧向移动，朝前模式通过覆盖配置约束路径跟随方向。

### A.6 VR 遥操作、双臂 IK 与安全限幅

**项目实现：**
- UDP 桥接：`src/openflex_vr_bridge/src/pose_bridge_node.cpp`
- 双臂 VR：`src/openflex_armx/openarmx_teleop_vr/openarmx_teleop_vr/openarmx_teleop_vr_node.py`
- 头部 VR：`src/openflex_head/openarmx_head_teleop_vr_pico/openarmx_head_teleop_vr_pico/head_teleop_node.py`
- 底盘摇杆：`src/openflex_chassis/system_bringup_layer/swerve_bringup/scripts/vr_teleop_node.py`

**UDP 协议格式：**

```text
HAND <L/R> px py pz qx qy qz qw trigger grip rate timestamp_ns
BTN  <L/R> <A/B/X/Y/J> pressed timestamp_ns
JOY  <L/R> x y timestamp_ns
HEAD/WAIST px py pz qx qy qz qw timestamp_ns
```

**双臂 IK（阻尼最小二乘）：**

```text
delta_q = J^T (J J^T + lambda^2 I)^-1 e
q <- q + delta_q
```

**头部相对姿态控制：**

```text
q_rel = inverse(q_ref) * q_current
(rel_yaw, rel_pitch) = euler_yxz(q_rel)
target = anchor + scale * relative_angle
```

**底盘摇杆：** 死区和指数曲线：

```text
deadzone(v) = 0, if |v| < dz
            = sign(v) * (|v|-dz)/(1-dz)
expo(v) = sign(v) * |v|^gamma
```

**参考论文：**
- Carpentier, J. et al. "The Pinocchio C++ Library." SII, 2019.
- Nakamura, Y., Hanafusa, H. "Inverse Kinematic Solutions with Singularity Robustness." ASME JDSMC, 1986.

---
### A.7 CANopen/CiA402 升降台控制与回零

**项目实现：**
- `src/openflex_lift_slide/lift_slide_driver/src/lift_slide_hardware_interface.cpp`

关键对象字典：

| 对象 | 含义 |
|---|---|
| `0x6040` | Controlword |
| `0x6041` | Statusword |
| `0x6060/0x6061` | Mode of Operation / Display |
| `0x6064` | Position Actual Value |
| `0x606C` | Velocity Actual Value |
| `0x607A` | Target Position |
| `0x60FF` | Target Velocity |
| `0x60FD` | Digital Inputs |
| `0x6098/0x6099/0x609A` | Homing method/speeds/acceleration |

单位换算：

```text
position_m = encoder_counts / counts_per_meter
counts_per_meter = 2,000,000
```

CiA402 上电启用序列：

```text
NMT start
Fault reset if needed
Shutdown      controlword = 0x0006
Switch on     controlword = 0x0007
Enable op     controlword = 0x000F
Set mode      0x6060 = velocity/position/homing
```

**软件回零逻辑：**

```text
1. 配置 HOME/POT/NOT 数字输入映射
2. 暂停异步 SDO 反馈线程
3. 读取 0x6064/0x606C/0x6041/0x60FD
4. 若 HOME 已触发，当前位置作为零点
5. 否则先向上搜索 HOME
6. 若先碰到上限 NOT，则反向向下搜索 HOME
7. HOME 连续两次采样有效后停止
8. position_offset_m = physical_position_m
9. 用户坐标 hw_position = physical_position - position_offset
10. 保存 ~/.lift_slide_calibration.yaml
```

**参考标准：**
- CiA 301: CANopen Application Layer and Communication Profile.
- CiA 402: CANopen Device Profile for Drives and Motion Control.

---

### A.8 LeRobot VLA 策略、ACT、Diffusion Policy 与 VLA 模型

**项目实现：**
- Follower：`external openflex_vla package/lerobot_robot_openflex_follower_ros2/`
- Teleoperator：`external openflex_vla package/lerobot_teleoperator_openflex_leader_ros2/`
- Launch：`external openflex_vla package: launch/wholebody_vla_record.launch.py`

底盘 `pose/trajectory` 标签积分公式（平面刚体积分）：

```text
theta_{t+1} = theta_t + omega * dt
x_{t+1} = x_t + (cos(theta_t) * vx - sin(theta_t) * vy) * dt
y_{t+1} = y_t + (sin(theta_t) * vx + cos(theta_t) * vy) * dt
```

**ACT（Action Chunking Transformer）：**

```text
policy(o_t) -> [a_t, a_{t+1}, ..., a_{t+H-1}]
```

训练用 L1/L2 动作重构损失和 CVAE latent 正则；部署时用时间集成做指数加权平均。

**Diffusion Policy：**

```text
epsilon ~ N(0, I)
a_k = sqrt(alpha_k) * a_0 + sqrt(1-alpha_k) * epsilon
network predicts epsilon conditioned on observations
```

推理时从噪声动作序列迭代去噪，能表达多模态动作分布。

**参考论文：**
- Zhao, T. Z. et al. "Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware." RSS, 2023. (ACT/ALOHA)
- Chi, C. et al. "Diffusion Policy: Visuomotor Policy Learning via Action Diffusion." RSS, 2023.
- Brohan, A. et al. "RT-1: Robotics Transformer for Real-World Control at Scale." RSS, 2023.
- Kim, M. J. et al. "OpenVLA: An Open-Source Vision-Language-Action Model." arXiv, 2024.
- Black, K. et al. "pi0: A Vision-Language-Action Flow Model for General Robot Control." arXiv, 2024.
- Cadene, R. et al. "LeRobot: State-of-the-art Machine Learning for Real-World Robotics in Pytorch." Hugging Face, 2024.

---

### A.9 参考论文与标准清单

| 方向 | 引用 |
|---|---|
| 舵轮/全向底盘 | Muir & Neuman, 1987；Campion et al., 1996 |
| 建图与重定位 | RTAB-Map；Besl & McKay, ICP, 1992 |
| 导航实现 | Nav2；OpenFlex SE(2) 规划器与 MPPI 控制器 |
| 栅格地图 | Moravec & Elfes, ICRA 1985；Bresenham, IBM Systems Journal 1965 |
| 路径规划 | Dijkstra, 1959；Hart, Nilsson & Raphael, A*, 1968 |
| IK/机器人动力学 | Nakamura & Hanafusa, 1986；Carpentier et al., Pinocchio, 2019 |
| CANopen/驱动 | CiA 301；CiA 402 |
| VLA/模仿学习 | ACT/ALOHA, 2023；Diffusion Policy, 2023；RT-1/RT-2, 2023；OpenVLA, 2024；pi0, 2024；LeRobot, 2024 |
| 移动操作/底盘 VLA 数据 | Galaxea Open-World/G0；AgiBot World；Mobile ALOHA；NaVILA |

---

**文档结束。** 本高级篇涵盖传感器系统（第一章）、建图算法与流程（第二章）、RTAB-Map 重定位与 TF 架构（第三章）、Nav2 导航与 MPPI 控制（第四章）、全身 VLA 数据采集训练推理（第五章）以及核心算法论文索引（附录）。配合基础篇使用，可完整理解 OpenFlex 全系统的工程实现和算法原理。
