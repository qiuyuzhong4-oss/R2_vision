# rc_nav

`rc_nav` 是本仓库中负责 RoboMaster 轮式底盘激光导航的子系统，覆盖了以下能力：

- Livox MID360 实机驱动与点云发布
- FAST_LIO / Point-LIO 激光里程计
- 基于 `slam_toolbox`、`AMCL`、`ICP`、`small_gicp` 的定位
- 基于 Nav2 的路径规划与导航
- Gazebo 仿真环境与地图资源
- 面向上层决策的导航桥接节点 `rc_simple_move`

这套代码既可以在当前电脑运行，也可以迁移到其他 Ubuntu 22.04 + ROS 2 Humble 电脑使用。为了减少环境差异带来的问题，建议新电脑严格按下面的依赖、目录和启动步骤配置。

## 1. 系统概览

导航链路大致如下：

```text
实机: Livox MID360
  -> /livox/lidar, /livox/lidar/pointcloud, /livox/imu
  -> imu_complementary_filter
  -> linefit_ground_segmentation
  -> pointcloud_to_laserscan
  -> FAST_LIO / Point-LIO
  -> slam_toolbox / AMCL / ICP / GICP
  -> Nav2 (Navfn + TEB)
  -> /cmd_vel

仿真: Gazebo + Livox 仿真插件
  -> 其余链路与实机基本一致
```

主入口是 `rc_nav_bringup`：

- `bringup_real.launch.py`: 实机启动
- `bringup_sim.launch.py`: 仿真启动

## 2. 目录说明

`26_R2_version/src/rc_nav/` 下主要模块如下：

| 目录 | 作用 |
| --- | --- |
| `rc_driver/` | 传感器驱动，目前主要是 `livox_ros_driver2` |
| `rc_localization/` | 定位相关算法，包括 `FAST_LIO`、`point_lio`、`icp_registration`、`small_gicp_relocalization` |
| `rc_navigation/` | Nav2 导航栈、TEB 控制器、costmap 插件 |
| `rc_perception/` | IMU 滤波、地面分割、点云转激光扫描 |
| `rc_nav_bringup/` | 总启动入口、配置文件、地图、PCD、RViz、URDF |
| `rc_simple_move/` | 上层决策到导航/底盘的桥接层，包名为 `rc_simple_move` |
| `rc_simulation/` | Gazebo 仿真世界、机器人模型、Livox 激光仿真 |

## 3. 环境要求

推荐环境：

- Ubuntu 22.04
- ROS 2 Humble
- `colcon`
- `rosdep`

建议安装方式：

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep
sudo rosdep init
rosdep update
```

如果是新电脑，建议把整个工作区放在纯英文路径下，例如 `~/ws_rc`。虽然当前仓库已经尽量兼容，但 ROS/CMake 在包含中文路径时仍可能出现第三方包兼容性问题。

## 4. 外部依赖

除了仓库内代码，还需要准备以下依赖：

### 4.1 ROS 2 常用系统依赖

建议先在工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

如果 `rosdep` 无法一次性补齐，请重点确认以下组件已经可用：

- Nav2
- slam_toolbox
- gazebo_ros_pkgs
- xacro
- robot_state_publisher
- joint_state_publisher
- imu_complementary_filter
- pointcloud_to_laserscan
- pcl 相关依赖
- `spatio_temporal_voxel_layer`

### 4.2 自定义消息依赖

`rc_simple_move` 依赖外部包 `rc_msgs`。如果你的工作区里没有 `rc_msgs`，有两种处理方式：

- 把 `rc_msgs` 一并放进同一个 `src/` 工作区后再编译
- 暂时不编译 `rc_simpal_move` 相关包

### 4.3 Livox 实机依赖

实机使用 `livox_ros_driver2` 时，需要先安装 Livox SDK2，并确保系统里能找到：

- `/usr/local/lib/liblivox_lidar_sdk_shared.so`
- 对应的头文件，如 `livox_lidar_api.h`

如果 Livox SDK2 没有正确安装，`livox_ros_driver2` 会在 CMake 配置阶段报错。

## 5. 编译

在工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

仓库中也保留了一个简单脚本：

```bash
bash src/rc_nav/build.sh
```

如果你只是验证导航部分，也可以只先编译相关包，但前提是外部依赖已经准备好。

## 6. 启动参数说明

`rc_nav_bringup` 常用参数如下：

| 参数 | 可选值 | 说明 |
| --- | --- | --- |
| `mode` | `nav` / `mapping` | `nav` 为导航模式，`mapping` 为建图模式 |
| `lio` | `fastlio` / `pointlio` | 选择激光里程计算法 |
| `localization` | `slam_toolbox` / `amcl` / `icp` / `gicp` | 导航模式下的定位方式 |
| `world` | 地图或场景名称 | 需要和 `map/`、`PCD/` 或仿真 world 文件名对应 |
| `lio_rviz` | `True` / `False` | 是否显示 LIO RViz |
| `nav_rviz` | `True` / `False` | 是否显示导航 RViz |
| `use_sim_time` | `True` / `False` | 是否使用仿真时间，通常仿真为 `True`，实机为 `False` |

说明：

- 推荐每次都显式传入 `world`、`mode`、`lio`，不要依赖 launch 默认值
- `mode:=nav` 时，建议显式指定 `localization`
- `mode:=mapping` 主要用于 `slam_toolbox` 建图
- `world` 区分大小写
- `icp` / `gicp` 定位除了使用 `map/<world>.yaml`，还需要 `PCD/<world>.pcd`

## 7. 仿真启动

仿真入口：`rc_nav_bringup/launch/bringup_sim.launch.py`

当前 Gazebo 场景支持：

- `RC_2026`

### 7.1 仿真导航示例

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rc_nav_bringup bringup_sim.launch.py \
    world:=RC_2026 \
    mode:=nav \
    lio:=fastlio \
    localization:=slam_toolbox \
    lio_rviz:=False \
    nav_rviz:=True
```

### 7.2 仿真建图示例

```bash
ros2 launch rc_nav_bringup bringup_sim.launch.py \
    world:=RC_2026 \
    mode:=mapping \
    lio:=fastlio \
    lio_rviz:=True \
    nav_rviz:=False
```

## 8. 实机启动

实机入口：`rc_nav_bringup/launch/bringup_real.launch.py`

建议：实机启动时务必显式传入 `world`，不要直接使用 launch 文件中的默认值。

实机启动时请使用你当前自己的地图/点云前缀，例如 `RC_2026`。

### 8.1 实机导航示例

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rc_nav_bringup bringup_real.launch.py \
    world:=RC_2026 \
    mode:=nav \
    lio:=fastlio \
    localization:=slam_toolbox \
    lio_rviz:=True \
    nav_rviz:=True
```

### 8.2 实机建图示例

```bash
ros2 launch rc_nav_bringup bringup_real.launch.py \
    world:=RC_2026 \
    mode:=mapping \
    lio:=fastlio \
    lio_rviz:=True \
    nav_rviz:=False
```

## 9. `rc_simple_move` 用法

如果你希望上层决策只发一个统一导航目标，而不是直接操作 Nav2，可以额外启动 `rc_simple_move`：

```bash
ros2 launch rc_simple_move simple_move.launch.py
```

注意：

- 目录名是 `rc_simple_move`
- 包名也是 `rc_simple_move`
- 它依赖外部消息包 `rc_msgs`

这个节点的作用是：

- PID 模式下直接输出速度控制
- Nav 模式下把目标转发给导航系统
- 对底盘统一输出速度接口

更详细的话题说明可以参考 `26_R2_version/src/rc_nav/rc_simple_move/README.md`。

## 10. 地图与资源约定

地图资源位于：

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            ├── map/
            └── PCD/
```

约定如下：

- 2D 地图使用 `map/<world>.yaml`
- ICP / GICP 先验点云使用 `PCD/<world>.pcd`
- 仿真 world 由 `pb_rc_simulation` 根据 `world` 参数加载

建议新增地图时统一使用同一个 basename，例如：

```text
map/MyMap.yaml
map/MyMap.pgm
PCD/MyMap.pcd
```

这样切换 `world:=MyMap` 时最省事。

## 11. 实机迁移到其他电脑时要改的地方

如果你要把 `rc_nav` 放到另一台电脑上，优先检查下面几项：

### 11.1 Livox 主机 IP

修改文件：

- `26_R2_version/src/rc_nav/rc_nav_bringup/config/reality/MID360_config.json`

需要确保：

- 雷达 IP 与当前网络一致
- 主机 IP 改成新电脑对应网口地址
- 端口没有被占用

### 11.2 雷达到车体外参

修改文件：

- `26_R2_version/src/rc_nav/rc_nav_bringup/config/reality/measurement_params_real.yaml`
- `26_R2_version/src/rc_nav/rc_nav_bringup/urdf/r2_robot_real.xacro`

如果新电脑接的是同一台车，通常不需要改；如果换了安装位置或车体结构，必须重新核对外参。

### 11.3 地图和 PCD 文件

需要确保新电脑上也同步了：

- `map/*.yaml` / `map/*.pgm`
- `PCD/*.pcd`

否则 `slam_toolbox`、`AMCL`、`ICP`、`GICP` 会因为找不到资源而无法正常定位。

## 12. 常见问题

### 12.1 `world` 启动后找不到地图或点云

检查：

- `map/<world>.yaml` 是否存在
- `PCD/<world>.pcd` 是否存在
- 文件名前缀是否完全一致，注意大小写

### 12.2 Livox 驱动启动了但没有点云

检查：

- SDK2 是否正确安装
- `MID360_config.json` 中主机 IP 是否是当前电脑网口地址
- 雷达与主机是否同网段
- `ros2 topic list` 中是否出现 `/livox/lidar`、`/livox/lidar/pointcloud`、`/livox/imu`

### 12.3 导航有地图但不出速度

优先检查：

- TF 是否完整，尤其是 `map -> odom -> base_link/livox_frame`
- LIO 是否稳定输出里程计
- 定位方式是否与当前资源匹配
- Nav2 生命周期节点是否都正常激活

### 12.4 新电脑编译不过

优先检查：

- 是否已经 `source /opt/ros/humble/setup.bash`
- 是否执行过 `rosdep install`
- 是否缺少 `rc_msgs`
- 是否缺少 Livox SDK2
- 工作区路径是否包含特殊字符

## 13. 推荐的最小验证流程

新电脑上建议按下面顺序验证：

1. 能否 `colcon build --symlink-install`
2. 仿真是否能启动：

```bash
ros2 launch rc_nav_bringup bringup_sim.launch.py \
    world:=RC_2026 \
    mode:=nav \
    lio:=fastlio \
    localization:=slam_toolbox
```

3. 检查关键话题：

```bash
ros2 topic list | grep -E 'livox|scan|odom|map|cmd_vel'
```

4. 仿真通过后，再切到实机验证

## 14. 相关入口文件

常用入口：

- `26_R2_version/src/rc_nav/rc_nav_bringup/launch/bringup_real.launch.py`
- `26_R2_version/src/rc_nav/rc_nav_bringup/launch/bringup_sim.launch.py`
- `26_R2_version/src/rc_nav/rc_navigation/rc_navigation/launch/bringup_rc_navigation.py`
- `26_R2_version/src/rc_nav/rc_simple_move/launch/simple_move.launch.py`

如果后续要继续完善文档，建议优先补充：

- 每种定位模式对应的适用场景
- 各地图的初始位姿说明
- 底盘控制接口和控制频率说明
- 实机网络拓扑图
