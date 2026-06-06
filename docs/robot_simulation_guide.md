# 机器人仿真模型与雷达配置

本文档记录当前 R2 仿真机器人、雷达安装、点云扫描和 RViz 显示的配置。改模型前先看这里，避免只改一个文件导致 TF、点云、导航互相不一致。

## 当前机器人参数

| 项目 | 当前值 |
| --- | --- |
| 底盘尺寸 | `0.6 x 0.6 x 0.1 m` |
| 轮子半径 | `0.06 m` |
| 轮子宽度 | `0.05 m` |
| 轮子位置 | `x=+-0.3, y=+-0.26` |
| 出生点 | `x=0.5, y=6.94, z=0.06, yaw=-1.57` |
| 雷达位置 | `x=0.36, y=0.0, z=0.70` |
| 雷达姿态 | `rpy=3.1415926 0.0 0.0` |
| 雷达扫描距离 | `17.5 m` |
| 点云下采样 | `downsample=4` |

雷达姿态含义：高度为 `70 cm`，真实安装方向为水平倒装。

## 机器人模型文件

标准仿真入口使用：

```text
26_R2_version/src/rc_nav/rc_nav_bringup/urdf/r2_robot_sim.xacro
```

单独启动 `pb_rc_simulation` 时使用：

```text
26_R2_version/src/rc_nav/rc_simulation/pb_rc_simulation/urdf/simulation_waking_robot.xacro
```

两个 xacro 目前保持同样的机器人和雷达配置。改一个时通常也要同步另一个。

## 雷达外参

bringup 会读取：

```text
26_R2_version/src/rc_nav/rc_nav_bringup/config/simulation/measurement_params_sim.yaml
```

当前值：

```yaml
base_link2livox_frame:
  xyz: "\"0.36 0.0 0.70\""
  rpy: "\"3.1415926 0.0 0.0\""
```

`xyz` 是 `base_link -> livox_frame` 的平移，`rpy` 是雷达真实安装姿态。这个配置会传给 `r2_robot_sim.xacro`。

## 地面分割高度

文件：

```text
26_R2_version/src/rc_nav/rc_nav_bringup/config/simulation/segmentation_sim.yaml
```

当前值：

```yaml
sensor_height: 0.70
r_max: 17.5
```

如果雷达高度改了，这里的 `sensor_height` 也要同步。否则地面分割会把地面或障碍分错。

## Livox 仿真插件

文件：

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_simulation/
            └── livox_laser_simulation_RO2/
                └── urdf/
                    └── mid360.xacro
```

当前关键配置：

```xml
<xacro:property name="laser_max_range" value="17.5"/>
<xacro:property name="samples" value="120000"/>
<xacro:property name="downsample" value="4"/>
...
<target_model>RC_2026</target_model>
<display_frame>livox_display_frame</display_frame>
<display_pointcloud_topic>${topic}/pointcloud_display</display_pointcloud_topic>
```

含义：

- `laser_max_range=17.5`：限制雷达最大距离。
- `samples=120000`、`downsample=4`：每帧约 30000 点，用于让仿真建图和 costmap 障碍显示更密。
- `target_model=RC_2026`：只接受命中 `RC_2026` 模型的射线。
- `display_frame` 和 `display_pointcloud_topic`：只服务 RViz 显示。

## RViz 显示 frame

真实雷达 frame：

```text
livox_frame
```

显示专用水平 frame：

```text
livox_display_frame
```

`livox_display_frame` 与雷达同位置，但姿态按水平安装发布。插件会额外发布：

```text
/livox/lidar/pointcloud_display
```

这只是显示修正，不改变建图输入。

## 改配置后的编译

如果改了 xacro、Livox 插件或 world：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  rc_nav_bringup \
  pb_rc_simulation \
  ros2_livox_simulation
source install/setup.bash
```

然后完整重启 Gazebo。雷达插件在机器人 spawn 时加载，运行中改文件不会生效。

## 修改建议

### 只想点云少一点

改 `mid360.xacro`：

```xml
<xacro:property name="downsample" value="10"/>
```

数字越大点越少；如果还卡，可以同时把 `samples` 降到 `80000` 或 `60000`。

### 只想扫得更远或更近

改：

```xml
<xacro:property name="laser_max_range" value="17.5"/>
```

同时检查：

```text
bringup_sim.launch.py 里的 pointcloud_to_laserscan range_max
segmentation_sim.yaml 里的 r_max
```

### 只想改变 RViz 显示

不要改 `measurement_params_sim.yaml`，也不要改 `livox_frame`。

只调整：

```text
livox_display_frame
/livox/lidar/pointcloud_display
```

### 真要改变雷达物理安装

需要同步：

```text
26_R2_version/
└── src/
    └── rc_nav/
        ├── rc_nav_bringup/
        │   ├── config/
        │   │   └── simulation/
        │   │       ├── measurement_params_sim.yaml
        │   │       └── segmentation_sim.yaml
        │   └── urdf/
        │       └── r2_robot_sim.xacro
        └── rc_simulation/
            └── pb_rc_simulation/
                └── urdf/
                    └── simulation_waking_robot.xacro
```

并重新编译重启。
