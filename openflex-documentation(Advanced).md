# OpenFlex Wheeled Humanoid Robot User Manual (Advanced)

English | [中文](./openflex-说明文档(高级)-CN.md)

---

> This document covers the perception, mapping, localization, navigation, VLA data collection/training/inference, and core algorithm details for the OpenFlex robot system.
>
> For hardware control, VR teleoperation, and subsystem basics, refer to the Basic manual.

---

## Table of Contents

- [Chapter 1: Sensor System](#chapter-1-sensor-system)
  - [1.1 Deployment Settings](#11-deployment-settings)
  - [1.2 Check Sensors Separately](#12-check-sensors-separately)
- [Chapter 2: Mapping](#chapter-2-mapping)
  - [2.1 Map in the Control Center](#21-map-in-the-control-center)
  - [2.2 Map from the Terminal](#22-map-from-the-terminal)
  - [2.3 Edit and Export the Map](#23-edit-and-export-the-map)
- [Chapter 3: Localization](#chapter-3-localization)
  - [3.1 Sensor Modes](#31-sensor-modes)
  - [3.2 Odometry and TF](#32-odometry-and-tf)
  - [3.3 Check Localization](#33-check-localization)
- [Chapter 4: Navigation](#chapter-4-navigation)
  - [4.1 Start Navigation](#41-start-navigation)
  - [4.2 Send Goals in RViz](#42-send-goals-in-rviz)
  - [4.3 Nav2 Configuration and Diagnostics](#43-nav2-configuration-and-diagnostics)
- [Chapter 5: Whole-Body VLA Data Collection, Training and Inference](#chapter-5-whole-body-vla-data-collection-training-and-inference)
  - [5.1 Overview](#51-overview)
  - [5.2 Quick Start](#52-quick-start)
  - [5.3 Schema](#53-schema)
  - [5.4 Training & Inference](#54-training--inference)
- [Appendix: Core Algorithm Details and References](#appendix-core-algorithm-details-and-references)
  - [A.1 Swerve Kinematics](#a1-swerve-kinematics)
  - [A.2 RTAB-Map Mapping and Relocalization](#a2-rtab-map-mapping-and-relocalization)
  - [A.3 Fused Odometry and Localization Corrections](#a3-fused-odometry-and-localization-corrections)
  - [A.4 SE(2) Planning and MPPI Control](#a4-se2-planning-and-mppi-control)
  - [A.5 VR IK & Safety](#a5-vr-ik--safety)
  - [A.6 LeRobot VLA](#a6-lerobot-vla)
  - [A.7 Full Reference List](#a7-full-reference-list)

---

## Chapter 1: Sensor System

### 1.1 Deployment Settings

Default mapping uses the Livox MID-360 LiDAR, its built-in IMU, and the base RealSense RGB-D camera. In **Deployment Center**, use **Lidar Configuration** and **Camera Configuration** to save the following values.

| Settings file | Fields used by navigation |
| --- | --- |
| `~/.openflex/lidar_config.yaml` | `host_network.ip` and `lidars.mid360.device_ip` |
| `~/.openflex/cameras_config.yaml` | `cameras.base.serial_no` |

At launch, `openflex_rtabmap` generates the Livox driver's JSON under `$ROS_HOME/openflex_rtabmap/`, using `~/.ros/openflex_rtabmap/` when `ROS_HOME` is unset. Restart the active launch after changing sensor settings. The [configuration reference](https://github.com/OpenFleX-Wheeled-Humanoid/openflex_rtabmap/blob/v1.0_basic/config/README.md) lists the package's sensor and navigation settings.

### 1.2 Check Sensors Separately

From the root of the built workspace, load ROS 2 and the workspace environment. The map commands in the following chapters use these same variables. Choose a fresh `MAP_ID` when creating a map.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
MAPS_ROOT="$(dirname "$PWD")/openflex_maps"
MAP_ID=map_cli_01
```

Start the sensors with the base controller disabled. For a LiDAR-only check, use `start_camera:=false`.

```bash
ros2 launch openflex_rtabmap hardware.launch.py \
  start_base:=false start_livox:=true start_camera:=true
```

In a second terminal with the same ROS environment, check the topic rates. Run each check separately and use **Ctrl+C** to move on to the next check.

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /camera/d435/color/image_raw
ros2 topic hz /camera/d435/aligned_depth_to_color/image_raw
```

Stop the sensor launch before starting mapping or navigation, which starts the required devices itself. The Control Center's sensor viewer is also available for separate checks.

## Chapter 2: Mapping

### 2.1 Map in the Control Center

1. Enable the chassis CAN interfaces. Stop any active robot control, teleoperation, and sensor previews.
2. Open **Navigation**, click **+** to create a map folder, and select it. Click **Map**.
3. Drive slowly through the area using **Swerve Base Control** in RViz. When done, click **Stop** in the Control Center and wait for the preview.

### 2.2 Map from the Terminal

With the variables from §1.2 set, start mapping in the terminal and drive the chassis in RViz. Press **Ctrl+C** when finished and wait for the process to exit and close the database.

```bash
ros2 launch openflex_rtabmap mapping.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID"
```

During mapping, LiDAR ICP odometry uses the IMU-stabilized frame as its motion guess. RTAB-Map combines the odometry, filtered point cloud, and RGB-D input to build the map. Mapping settings are in `config/mapping/rtabmap_mapping.yaml` and `config/mapping/mapping_cloud_validator.yaml` within `openflex_rtabmap`.

### 2.3 Edit and Export the Map

In the Control Center, select the map and click **Edit**. Drag the brush over no-go areas. Use **Eraser** only where you have verified the floor is clear. **Ctrl+Z** undoes the last stroke. Click **Export** in edit mode and wait for confirmation. Export each new map once, even when it needs no annotations.

From the terminal, stop mapping before running the export. The export command requires `rtabmap-export` in the ROS environment. Use the Control Center to apply annotations to a map created from the terminal.

```bash
ros2 launch openflex_rtabmap tools.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" tool:=export
```

The commands above and the Control Center use the `openflex_maps` directory next to the workspace. These are the main files. The checked copies are created when exporting from the Control Center.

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

Keep the original database with the map. RTAB-Map uses the `.db` for relocalization, while Nav2 uses the occupancy grid YAML and PGM. Navigation prefers the checked grid when present. You can pass a manually edited grid with `map_yaml:=/absolute/path/to/edited.yaml`. Preserve the original dimensions, resolution, and origin, and make the YAML's `image` field point to the edited image.

To inspect the saved database offline, use the database viewer in the same ROS environment.

```bash
ros2 launch openflex_rtabmap tools.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" tool:=viewer
```

## Chapter 3: Localization

### 3.1 Sensor Modes

| Mode | How it uses the saved map |
| --- | --- |
| **Camera Mode** (`sensor_mode:=camera`) | Matches RGB-D features against the database and uses Livox ICP to verify the match. |
| **LiDAR Mode** (`sensor_mode:=lidar`) | Uses Livox point cloud registration. This mode leaves the base camera off. |

Choose the sensor mode on the Control Center's **Navigation** page or pass it to `navigation.launch.py`.

### 3.2 Odometry and TF

In the default navigation configuration, the wheel and IMU EKF publishes `/odom_fused` and `odom → base_link`. RTAB-Map matches observations against the saved database. The `map_odom_smoother` uses its estimates to publish `map → odom`. The robot model provides the base-to-sensor transforms. The localization monitor reports the current tracking state on `/rtabmap/localization_state`.

### 3.3 Check Localization

Start navigation with the selected map and confirm in RViz that the robot position and heading agree with the mapped surroundings before sending a goal. For a separate LiDAR localization check, stop navigation and run the following. This launch starts localization without the full Nav2 stack.

```bash
ros2 launch openflex_rtabmap localization.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID"
```

In a second sourced terminal, inspect the localization state, fused odometry, and TF. Run the checks separately. If the pose is wrong, check the map ID and database, LiDAR data, and, in camera mode, the RGB and depth streams.

```bash
ros2 topic echo /rtabmap/localization_state
ros2 topic hz /odom_fused
ros2 run tf2_ros tf2_echo map base_link
```

## Chapter 4: Navigation

### 4.1 Start Navigation

In the Control Center, select the exported map, choose the sensor and motion modes, and click **Start Navigation**. To start from the terminal with the same map, run:

```bash
ros2 launch openflex_rtabmap navigation.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" \
  sensor_mode:=camera motion_mode:=omni exit_with_rviz:=true
```

Use `motion_mode:=omni` for omnidirectional motion or `motion_mode:=heading_forward` to have the chassis generally face along the route. Use `sensor_mode:=lidar` for LiDAR-only relocalization. With `exit_with_rviz:=true`, closing RViz shuts down the launch. You can also press **Ctrl+C**. In the Control Center, use **Stop** to end the session.

### 4.2 Send Goals in RViz

- **Single Goal** starts navigation when you set a goal position and heading with **Nav2 Goal**.
- **Waypoints** and **Through Poses** let you add targets in order with **Nav2 Goal**. Click **Start Route** to begin.
- **Pause** and **Resume** suspend and continue the task. **Cancel** keeps the target for retry. **Reset** clears the targets while localization and Nav2 stay running.

### 4.3 Nav2 Configuration and Diagnostics

| Component | Configuration and behavior |
| --- | --- |
| Global planner and local controller | `nav2_mppi.yaml` configures the SE(2) planner and MPPI controller. `nav2_heading_forward.yaml` applies the heading-forward overrides. |
| Occupancy grid and costmaps | Nav2 loads the exported map as the static map and adds live obstacle information. Both costmaps use the collision outline in `robot_footprint.yaml`. |
| Velocity commands | Nav2 and manual commands pass through arbitration and the corresponding smoothing and safety stages. The chassis receives `/rtabmap/cmd_vel_final`. |
| Collision monitoring | The navigation launch enables Collision Monitor by default, with point cloud inputs and stop and slowdown zones. |
| Behavior trees | `navigate_to_pose_replan_on_invalid.xml` handles a single goal. `navigate_through_poses.xml` handles **Through Poses**. |

If a route fails, first check the pose and map in RViz, then the global path and both costmaps. Confirm the target is in a traversable area. If a path exists but the robot does not move, inspect the localization state and the final chassis command to distinguish a localization or command issue from a drivetrain issue. See the [configuration reference](https://github.com/OpenFleX-Wheeled-Humanoid/openflex_rtabmap/blob/v1.0_basic/config/README.md) for the relevant YAML files.

---

## Chapter 5: Whole-Body VLA Data Collection, Training and Inference

### 5.1 Overview

For long-distance chassis motion, use the Nav2 navigation workflow in Chapter 4. The VLA extension handles data collection and learned control.

Uses LeRobot's Robot/Follower + Teleoperator/Leader abstraction. VR teleoperation provides real-time control; LeRobot records observations and actions. During inference, trained policy outputs actions back to ROS2.

Note: VLA data collection, training, and inference are optional extension modules. The current OpenFlex base source package does not include the `openflex_vla` implementation. Commands using `<openflex_vla_package>` must be replaced with the actual ROS package name provided by the installed VLA extension.

### 5.2 Quick Start

```bash
# Hardware + SLAM + cameras
ros2 launch <openflex_vla_package> wholebody_vla_record.launch.py

# VR teleoperation
ros2 launch openarmx_integrated_bringup integrated_vr_teleop.launch.py

# Record
python3 scripts/lerobot_record_openflex.py \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --robot.ros2.enable_base=true \
  --robot.ros2.base_action_mode=pose \
  --dataset.repo_id=YOUR_NAME/task --dataset.fps=15
```

### 5.3 Schema

**Observation:** 16 arm joints + 2 head + 2 lift + 3 base twist + 3 episode-local pose + 4 RGB cameras = 26 scalars + 4 images.

**Action (common):** 16 arm + 2 head + 1 lift = 19 dims. Base action depends on mode:
- `pose`: +3 (base_target_x/y/theta) = 22 total
- `trajectory`: +24 (8 future points × 3) = 43 total  
- `twist`: +3 (vx/vy/wz) = 22 total

### 5.4 Training & Inference

Policies: ACT (50-200 eps), Diffusion Policy (100-500), VLA models (500+).

Inference: close VR, set `skip_send_action=false`. `pose/trajectory` modes publish `/vla/base_path`; `twist` publishes `/cmd_vel` directly.

---

## Appendix: Core Algorithm Details and References

### A.1 Swerve Kinematics

IK: `vx_i = vx - ω*yi`, `vy_i = vy + ω*xi`, `angle = atan2(vy_i, vx_i)`, `speed = sqrt(...)`.
FK: Least-squares pseudo-inverse. Midpoint integration for odometry.

Refs: Muir & Neuman 1987; Campion et al. 1996.

### A.2 RTAB-Map Mapping and Relocalization

RTAB-Map builds a map from odometry and synchronized observations. During localization it matches new observations against the saved database. Camera mode finds candidates using RGB-D features and verifies them using Livox ICP. LiDAR mode uses point cloud registration.

### A.3 Fused Odometry and Localization Corrections

The navigation EKF fuses wheel odometry and IMU data. The default `map_odom_smoother` checks RTAB-Map corrections against fused odometry and publishes a smoothed `map → odom` transform.

### A.4 SE(2) Planning and MPPI Control

The SE(2) planner searches over planar position and heading. The MPPI controller scores candidate motion sequences and generates chassis velocity commands. Omnidirectional mode permits lateral motion. Heading-forward mode applies a configuration overlay to guide the robot along the path heading.

### A.5 VR IK & Safety

Pinocchio damped least-squares IK, step limiting, joint clamping. Head: relative quaternion control with soft limits.

Refs: Carpentier et al. "Pinocchio" 2019; Siciliano et al. 2009.

### A.6 LeRobot VLA

ACT action chunking, Diffusion Policy denoising, episode-local odom design avoiding global drift.

Refs: Zhao et al. "ACT" RSS 2023; Chi et al. "Diffusion Policy" RSS 2023; Cadene et al. "LeRobot" 2024.

### A.7 Full Reference List

| Domain | References |
|--------|-----------|
| Swerve kinematics | Muir & Neuman 1987; Campion et al. 1996 |
| Mapping and relocalization | RTAB-Map; Besl & McKay, ICP, 1992 |
| Navigation | Nav2; OpenFlex SE(2) planner and MPPI controller |
| Robotics/IK | Carpentier et al. Pinocchio 2019; Nakamura & Hanafusa 1986 |
| CANopen | CiA 301; CiA 402 |
| VLA | ACT 2023; Diffusion Policy 2023; RT-1/RT-2 2023; OpenVLA 2024; pi0 2024; LeRobot 2024 |

---

**End of Advanced Manual.**
