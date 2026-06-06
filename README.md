# 26_R2_version

`26_R2_version` 是 RoboMaster 2026 R2 机器人 ROS 2 Humble 工作空间，主要包含相机、视觉决策、串口通信、激光建图、定位、导航和 Gazebo 仿真相关代码。

当前项目重点是基于 `RC_2026` 场地模型完成仿真建图与导航验证：使用 Livox/MID360 仿真雷达获取点云，通过 FAST-LIO、slam_toolbox、ICP 等模块生成地图、完成定位，并交给 Nav2 进行路径规划和控制。

本项目由 `/home/robofish/MOVE_AI` 迁移而来，但 R2 当前导航地图不依赖 MOVE_AI 中的 `*.posegraph` 文件。R2 常规运行只需要 Nav2 的 `*.yaml/*.pgm` 2D 栅格地图和 ICP/GICP 的 `*.pcd` 点云地图；`*.posegraph` 只是 slam_toolbox 保存的建图会话状态，只有继续加载 slam_toolbox 建图/定位时才需要。

## 项目概括

本仓库主要实现以下功能：

- Gazebo 中加载 `RC_2026` 比赛场地和 R2 机器人模型。
- 使用 Livox/MID360 仿真雷达发布 `/livox/lidar` 和 `/livox/lidar/pointcloud`。
- 通过 FAST-LIO 生成 3D 点云地图。
- 通过 slam_toolbox 或 map_server 使用 2D 栅格地图。
- 通过 ICP 将实时点云和已有 PCD 地图匹配，发布 `map -> odom` 定位变换。
- 通过 Nav2 完成导航规划和速度控制。
- 支持单相机和双相机（双 D435）AprilTag 视觉检测、上台阶决策和串口通信。

## 使用流程概括

### 1. 编译工作空间

每次新终端先进入工作区并加载 ROS 环境：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

如果只改了消息和串口驱动，可以单独编译相关包：

```bash
colcon build --symlink-install --packages-select rc_msgs rc_serial_driver
source install/setup.bash
```
```



```
## 实机运行
实机导航：
```bash
  ros2 launch rc_nav_bringup bringup_real.launch.py \
    world:=RC_2026 \
    mode:=nav \
    localization:=gicp \
    lio:=fastlio \
    nav_rviz:=True \
    lio_rviz:=True

```
```
```
## 查看欧拉角
```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run tf2_ros tf2_echo map base_link
```

实机航点导航脚本：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/rc26_nav.py \
  --waypoints-file src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml
```

如果要临时使用同一个速度跑完所有点：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 scripts/rc26_nav.py \
  --waypoints-file src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml \
  --speed 0.50
```

`rc26_nav.py` 默认通过 `/nav_goal` 调用 `rc_simple_move`，由 `rc_simple_move` 把 Nav2 的 `/cmd_vel` 转发为 `/cmd_vel_move`，再由 `rc_serial_driver` 通过串口发给下位机。检查下位机是否能收到速度时，重点看：

```bash
ros2 topic hz /cmd_vel_move
ros2 topic echo /cmd_vel_move
ros2 topic info /cmd_vel_move -v
```
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /serial_tx_raw


`/cmd_vel_move` 必须有发布者 `global_position_listener`，并且订阅者里要有 `rc_serial_driver`。

航点和速度在 YAML 中设置：

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── waypoints/
                └── real_nav_waypoints.yaml
```

```yaml
frame_id: map
speed: 0.35
wait_time: 0.0

waypoints:
  - name: point_1
    x: 0.5
    y: 6.94
    yaw: 0.0
    speed: 0.30
    wait_time: 1.0
```

其中 `speed` 为速度上限，单位是 `m/s`。文件开头的 `speed` 是默认速度，每个点里的 `speed` 会覆盖默认速度；脚本启动参数 `--speed` 会覆盖所有点的速度。

### 5. 启动串口通信

串口驱动负责把 `/cmd_vel_move`、`/step_cmd`、`/data_ai` 等 ROS 话题转换成下位机串口协议，并把下位机反馈发布到 `/data_mcu`。

启动串口驱动：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rc_serial_driver rc_serial_driver.launch.py
```

查看解析后的下位机反馈数据：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /data_mcu
```


检查解析后的反馈是否持续刷新：

```bash
ros2 topic hz /data_mcu
```

`feedback_cmd` 表示反馈帧类型，例如 `144` 是 `0x90`，对应 `PC_FEEDBACK_CHASSIS` 底盘反馈；`146` 是 `0x92`，对应 `PC_FEEDBACK_STEP` 台阶反馈。

查看上位机已经发给下位机的解析后数据：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /data_pc
```

`command_cmd` 表示上位机发送帧类型：

```text
1 = 0x01 = PC_CMD_HEARTBEAT，心跳
16 = 0x10 = PC_CMD_CHASSIS，底盘速度，只看 vx/vy/wz
17 = 0x11 = PC_CMD_POLE，极坐标/抬杆命令，只看 pole_mode/pole_lift_front/pole_lift_back
18 = 0x12 = PC_CMD_STEP，台阶命令，step_template 是 PC_StepTemplate_t 模板枚举，step_travel_dir 是 PC_StepDir_t 行进方向，yaw 字段是弧度
32 = 0x20 = PC_CMD_IMU，车身姿态，只看 qw/qx/qy/qz/roll/pitch/yaw
```

如果只看底盘速度发送帧：

```bash
ros2 topic echo /data_pc --filter "m.command_cmd == 16"
```

如果只看台阶命令发送帧：

```bash
ros2 topic echo /data_pc --filter "m.command_cmd == 18"
```

也可以直接手动发一条台阶命令测试 18 号帧：

```bash
ros2 topic pub --once /step_cmd rc_msgs/msg/StepCmd "{template_id: 1, travel_dir: 0, target_yaw_rad: 0.0, yaw_tolerance_rad: 0.1}"
```

如果只看极坐标/抬杆命令发送帧：

```bash
ros2 topic echo /data_pc --filter "m.command_cmd == 17"
```

如果只看车身姿态发送帧：

```bash
ros2 topic echo /data_pc --filter "m.command_cmd == 32"
```

默认串口参数在：

```text
src/rc_serial_driver/config/serial_driver.yaml
```

默认设备为 `/dev/ttyACM0`，波特率为 `115200`。如果下位机枚举成 `/dev/ttyUSB0` 或其他设备名，修改 `serial_driver.yaml` 中的 `device_name` 后重新启动串口驱动。

### 6. 启动决策节点

决策包现在拆成两个节点：`kfs_planner` 只根据 `/operator/kfs_info` 规划 KFS 路径，发布 `/r2/action_sequence`、`/r2/waypoint_sequence` 和 `/r2/step_sequence`；`step_node` 只消费 `/r2/step_sequence`，在导航到对应 KFS 触发点后通过 `/step_cmd` 给下位机发送台阶模板命令。启动前建议先启动实机导航和串口驱动，保证 `/nav_status` 与 `/data_mcu` 都有数据。

启动决策：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rc_decision rc_decision.launch.py
```

检查决策相关话题：

```bash
ros2 topic list | grep -E "operator/kfs_info|r2/action_sequence|r2/waypoint_sequence|r2/step_sequence|step_cmd|nav_status|data_mcu"
```

实机完整启动顺序建议：

```text
1. 启动实机导航：ros2 launch rc_nav_bringup bringup_real.launch.py ...
2. 启动串口驱动：ros2 launch rc_serial_driver rc_serial_driver.launch.py
3. 启动决策节点：ros2 launch rc_decision rc_decision.launch.py
```

## 核心模块概括

| 模块 | 作用 |
| --- | --- |
| `rc_nav_bringup` | 仿真和实机的统一启动入口 |
| `pb_rc_simulation` | Gazebo 场地、机器人模型和仿真启动 |
| `ros2_livox_simulation` | Livox/MID360 雷达仿真插件 |
| `fast_lio` | 3D 激光惯性建图 |
| `icp_registration` | 点云地图匹配定位，发布 `map -> odom` |
| `rc_navigation` | Nav2 参数、RViz 配置和导航启动 |
| `linefit_ground_segmentation_ros` | 地面分割，提取障碍物点云 |
| `pointcloud_to_laserscan` | 将点云转换为 2D 激光数据 |
| `rc_camera_driver` | D435 相机采集和 YOLO 检测 |
| `rc_decision` | KFS 路径规划和台阶命令触发 |
| `rc_serial_driver` | 上位机和 MCU 串口通信 |
| `rc_msgs` | 项目自定义 ROS 2 消息 |

## 关键话题概括

| 话题 | 用途 |
| --- | --- |
| `/livox/lidar` | Livox CustomMsg，FAST-LIO 使用 |
| `/livox/lidar/pointcloud` | 原始 PointCloud2，ICP、地面分割使用 |
| `/livox/lidar/pointcloud_display` | RViz 显示用点云 |
| `/segmentation/obstacle` | 分割后的障碍物点云 |
| `/scan` | 点云转换后的 2D LaserScan |
| `/map` | 2D 栅格地图 |
| `/tf` | 坐标变换 |
| `/cmd_vel` | 底盘速度控制 |
| `/speed_limit` | Nav2 速度限制，实机航点脚本使用 |

## 地图文件概括

导航依赖以下地图文件：

```text
26_R2_version/src/rc_nav/rc_nav_bringup/map/RC_2026.yaml
26_R2_version/src/rc_nav/rc_nav_bringup/map/RC_2026.pgm
26_R2_version/src/rc_nav/rc_nav_bringup/PCD/RC_2026.pcd
```

其中：

- `RC_2026.yaml` 和 `RC_2026.pgm` 是 Nav2 使用的 2D 栅格地图。
- `RC_2026.pcd` 是 ICP 使用的 3D 点云地图。
- R2 当前没有也不要求 `RC_2026.posegraph`。只有在使用 `localization:=slam_toolbox` 加载 slam_toolbox 历史建图状态时，才需要额外准备同名前缀的 `.posegraph` 文件；默认实机推荐 `localization:=icp`。

## 常用检查命令

检查关键话题：

```bash
ros2 topic list | grep -E 'livox|scan|map|cmd_vel|speed_limit|tf'
```

检查点云是否有数据：

```bash
ros2 topic hz /livox/lidar/pointcloud
```

检查 ICP 是否发布定位：

```bash
ros2 run tf2_ros tf2_echo map odom
```

检查 Nav2 是否输出速度：

```bash
ros2 topic echo /cmd_vel
```

清理残留仿真和显示进程：

```bash
pkill -x gzserver
pkill -x gzclient
pkill -x rviz2
ros2 daemon stop
ros2 daemon start
```

## 项目结构概括

```text
26_R2_version/
├── configs/                        # 全局配置文件
├── docs/                           # 项目说明文档
├── scripts/                        # Python 辅助脚本
│   ├── auto_mapping.py             # 仿真建图自动巡航
│   └── real_nav_waypoints.py       # 实机航点导航
├── src/                            # ROS 2 源码包
│   ├── rc_camera_driver/           # 相机驱动封装
│   ├── rc_decision/                # 视觉检测（单相机/双相机）和决策
│   ├── rc_msgs/                    # 自定义消息
│   ├── rc_nav/                     # 激光建图、定位、导航、仿真
│   ├── rc_serial_driver/           # 串口通信
│   ├── rc_space_coordinates_system/ # 坐标变换和点云工具
│   ├── utils/                      # 通用 Python 工具
│   └── data/                       # 标定数据输出
├── build/                          # colcon 构建产物
├── install/                        # colcon 安装产物
└── log/                            # colcon 日志
```

`26_R2_version/src/rc_nav/` 是导航相关核心目录：

```text
26_R2_version/src/rc_nav/
├── rc_nav_bringup/                 # bringup_sim 和 bringup_real 启动入口
├── rc_simulation/                  # Gazebo 仿真、机器人模型、雷达插件
├── rc_localization/                # FAST-LIO、Point-LIO、ICP 定位
├── rc_perception/                  # 地面分割、点云转 LaserScan
├── rc_navigation/                  # Nav2 参数、RViz 配置
└── rc_simple_move/                 # 简单运动控制
```

## 文档入口

- `26_R2_version/docs/navigation_simulation_guide.md`：仿真启动和 RViz 显示。
- `26_R2_version/docs/navigation_map_guide.md`：2D 地图和 3D 点云生成。
- `26_R2_version/docs/robot_simulation_guide.md`：机器人模型、雷达姿态和仿真参数。
- `26_R2_version/docs/intel_d435_setup.md`：Intel RealSense D435（单相机和双相机）和 AprilTag 检测。

## 注意事项

- 每个新终端都要执行 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`。
- 修改 C++ 源码后需要重新 `colcon build`。
- 修改 launch、yaml、rviz 文件时，当前工作区使用 `--symlink-install`，通常不需要重新编译。
- 仿真导航前必须确认地图文件存在。
- ICP 导航需要 `/livox/lidar/pointcloud` 正常发布，并且 `RC_2026.pcd` 可用。
- 如果 RViz 或 Gazebo 打不开，先清理残留进程再重新启动。
# 2026_RC_R2
# 2026_RC_R2
# 2026_RC_R2
# 2026_RC_R2
# 2026_RC_R2
