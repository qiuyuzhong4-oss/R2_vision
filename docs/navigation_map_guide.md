# 建图流程指南

本文档说明如何对 RC_2026 比赛场地进行 SLAM 建图，生成导航可用的 2D 地图和 3D 点云。

## 建图产物

```
26_R2_version/src/rc_nav/rc_nav_bringup/
├── map/
│   ├── RC_2026.yaml   # 2D 地图元数据
│   └── RC_2026.pgm    # 2D 栅格地图
└── PCD/
    └── RC_2026.pcd     # 3D 点云地图
```

R2 当前仓库不包含也不强制要求 `RC_2026.posegraph`。该文件是 slam_toolbox 的建图会话状态，只在需要继续加载 slam_toolbox 历史建图状态时使用；常规 Nav2/ICP 导航使用上面三个文件即可。

---

## 一、编译

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```


# 加载本地工作空间的安装环境（编译后需要执行）
source /opt/ros/humble/setup.bash
source install/setup.bash

---

## 二、启动建图

### 仿真 2D + 3D 同时建图

```bash
ros2 launch rc_nav_bringup bringup_sim.launch.py \
  world:=RC_2026 mode:=mapping lio:=fastlio \
  scan_source:=pointcloud \
  nav_rviz:=True lio_rviz:=True \
  spawn_x:=0.5 spawn_y:=6.94
```

| 参数 | 作用 |
| --- | --- |
| `scan_source:=pointcloud` | 使用仿真 Livox 点云生成 `/scan`，同时启动 FAST-LIO |
| `nav_rviz:=True` | 启动 2D 建图 RViz，显示 slam_toolbox 的 `/map` |
| `lio_rviz:=True` | 启动 3D 建图 RViz，显示 FAST-LIO 的 `cloud_map` |

等待 Gazebo、RViz、`slam_toolbox` 和 FAST-LIO 都启动稳定后再进行下一步。

### 实体 2D + 3D 同时建图

```bash
ros2 launch rc_nav_bringup bringup_real.launch.py \
  mode:=mapping lio:=fastlio \
  nav_rviz:=True lio_rviz:=True
```

| 参数 | 作用 |
| --- | --- |
| `nav_rviz:=True` | 启动 2D 建图 RViz，显示 slam_toolbox 的 `/map` |
| `lio_rviz:=True` | 启动 3D 建图 RViz，显示 FAST-LIO 的 `cloud_map` |

同时启动两个 RViz 窗口，同时进行 2D 和 3D 建图，建图完成后分别保存。

> 实体建图启动后需要手动控制机器人移动，可用 WASD 键盘遥控或手柄。

### 实体建图注意事项

**启动前检查：**
- 确认 MID360 雷达已上电并通过网线连接到工控机
- 检查 `MID360_config.json` 中的雷达配置是否正确
- 确认工控机 IP 与雷达配置在同一网段

**建图过程中：**
- 保持匀速移动，避免急加速或急转弯
- 优先扫描场地边界，建立全局约束
- 2D 建图注意 `/scan` 话题是否正常输出
- 3D 建图注意 FAST-LIO 的 `cloud_map` 是否正常累积

**话题检查命令：**
```bash
# 检查雷达点云
ros2 topic hz /livox/lidar/pointcloud

# 检查 IMU 数据
ros2 topic hz /livox/imu

# 检查 2D 扫描
ros2 topic hz /scan

# 检查 Fast-LIO 状态
ros2 topic hz /Odometry/imu_60hz
```

---

## 三、运行自动巡航

### 仿真自动巡航

```bash
# 2D 建图巡航
python3 scripts/auto_mapping.py --mode 2d

# 3D 建图巡航
python3 scripts/auto_mapping.py --mode 3d
```

### 实体手动遥控

实体环境使用遥控器控制机器人移动：


> 建议保持匀速慢速移动，覆盖完整场地后再保存地图。

---

## 四、保存地图

### 4.1 保存 2D 地图

地图来源：`/scan` → `slam_toolbox` → `/map`

> 不要把 PCD 直接投影成最终导航地图；坡道、高台、台阶会让高度阈值判断不稳定。

```bash
# 确认数据流正常
ros2 topic hz /scan
ros2 topic info /map -v

# 保存地图（自动巡航覆盖完整场地后执行）
ros2 run nav2_map_server map_saver_cli \
  -f src/rc_nav/rc_nav_bringup/map/RC_2026
```

备份旧地图：
```bash
mkdir -p src/rc_nav/rc_nav_bringup/map/backup_$(date +%Y%m%d_%H%M%S)
cp src/rc_nav/rc_nav_bringup/map/RC_2026.* \
   src/rc_nav/rc_nav_bringup/map/backup_$(date +%Y%m%d_%H%M%S)/
```

### 4.2 保存 3D 点云

```bash
# 检查服务
ros2 service list | grep map_save

# 保存
ros2 service call /map_save std_srvs/srv/Trigger {}
```

### 4.3 可选：保存 posegraph 文件

`posegraph` 文件用于保存 slam_toolbox 的建图状态，支持后续继续建图或使用 `localization:=slam_toolbox` 加载历史建图状态。R2 默认实机导航推荐 `localization:=icp`，不需要 `.posegraph`。

```bash
# 保存 posegraph（在建图过程中或完成后执行，可选）
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: 'RC_2026'}}"
```

slam_toolbox 通常会保存到：
```
~/.ros/slam_toolbox/
├── RC_2026.posegraph   # 可选建图状态文件，R2 常规导航不要求
└── RC_2026.pgm        # 对应的栅格地图
```
其中 `~/.ros` 是 ROS 默认的缓存目录，`~` 表示当前用户主目录（如 `/home/robofish/`）。

如果后续要用本项目的 `localization:=slam_toolbox` 分支加载这个状态，需要把同名前缀的 `.posegraph` 放到 `src/rc_nav/rc_nav_bringup/map/` 下：

```bash
cp ~/.ros/slam_toolbox/RC_2026.posegraph src/rc_nav/rc_nav_bringup/map/
```

**加载已有 posegraph 继续建图**：修改对应的 `mapper_params_online_async_*.yaml`：
```yaml
slam_toolbox:
  ros__parameters:
    mode: mapping
    map_file_name: ~/.ros/slam_toolbox/RC_2026  # 去掉注释并填入路径
```

---

## 五、参数调节

### 5.1 点云密度（仿真 Livox/MID360）

配置文件：`src/rc_nav/rc_simulation/livox_laser_simulation_RO2/urdf/mid360.xacro`

```xml
<xacro:property name="samples" value="120000"/>
<xacro:property name="downsample" value="4"/>
<!-- 约 30000 点/帧 = samples / downsample -->
```

| 场景 | samples | downsample | 点数/帧 |
| --- | --- | --- | --- |
| 性能优先 | 60000 | 8 | 7500 |
| 平衡 | 80000 | 4 | 20000 |
| 建图更密 | 120000 | 4 | 30000 |

> 改完后需重新展开机器人模型并完整重启 Gazebo。

### 5.2 Fast-LIO 参数

配置文件：`src/rc_nav/rc_nav_bringup/config/simulation/fastlio_mid360_sim.yaml`

```yaml
mapping:
    acc_cov: 0.08    # IMU 加速度过程噪声，越大越信任 scan-matching
    gyr_cov: 0.08    # IMU 角速度过程噪声
    b_acc_cov: 0.0005
    b_gyr_cov: 0.0005
```

仿真环境中 IMU 数据来自 Gazebo，精度有限。增大 `acc_cov`/`gyr_cov` 可抑制外圈行驶时的点云偏移。可上调至 `0.1`–`0.5`，但过大会导致急转时易丢。

### 5.3 障碍物判断原则

当前场地有坡道、高台、20cm 台阶和周边墙体，推荐逻辑：

| 类型 | 处理方式 |
| --- | --- |
| 坡道、可行驶高台 | `/scan + slam_toolbox` 建成可通行区域 |
| 台阶、墙体、围挡 | `/scan` 表现占据边界，进入 `/map` |
| 临时障碍、扫描噪声 | 交给 Nav2 costmap 实时处理 |

---

## 六、导航验证

### 6.1 加载 2D 地图导航

```
静态 2D 地图 → Nav2 全局定位/规划
实时 /scan / 点云 → local/global costmap 动态避障
```

```bash
ros2 launch rc_nav_bringup bringup_sim.launch.py \
  world:=RC_2026 mode:=nav localization:=amcl \
  lio:=fastlio nav_rviz:=True gazebo_gui:=True
```

- `localization:=amcl` 加载 `RC_2026.yaml / RC_2026.pgm` 静态地图
- `localization:=slam_toolbox` 适合在线扫描建图/边建图边导航；如果用于加载历史状态，需要准备 `RC_2026.posegraph`
- 蓝色/青色点通常是实时 `/scan`，不是最终地图障碍物
- 黑色占据栅格是保存的 2D 静态障碍物
- 红色/粉色区域是 Nav2 costmap 膨胀区

### 6.2 调试显示层（RViz）

| 查看内容 | 开关操作 |
| --- | --- |
| 静态地图 | 开 `Map`，关 `Costmap` / `VoxelGrid` |
| 实时扫描 | 开 `LaserScan` |
| 导航代价 | 开 `Local Costmap` 或 `Global Costmap` |
| 坐标系干扰 | 关 `TF` 显示，不影响实际导航 |

---

## 七、配置检查

### 7.1 扫描链路

```bash
ros2 topic hz /livox/lidar/pointcloud
ros2 topic hz /segmentation/obstacle
ros2 topic hz /scan_raw
ros2 topic hz /scan
ros2 topic info /map -v
```

配置文件：`src/rc_nav/rc_nav_bringup/launch/bringup_sim.launch.py`

| 参数 | 作用 |
| --- | --- |
| `min_height` / `max_height` | 决定哪些高度的点进入 `/scan` |
| `range_min` / `range_max` | `/scan` 有效距离 |
| `target_frame` | 按哪个坐标系投影扫描 |
| `scan_angle_rotate_node` | 修正 `/scan_raw → /scan` 的角度 |

### 7.2 Costmap 参数

配置文件：`src/rc_nav/rc_nav_bringup/config/simulation/nav2_params_sim.yaml`

| 参数位置 | 作用 |
| --- | --- |
| `local_costmap.obstacle_layer.scan` | 近距离实时避障 |
| `local_costmap.inflation_layer.inflation_radius` | 局部障碍膨胀半径 |
| `global_costmap.static_layer` | 订阅保存好的 `/map` |
| `global_costmap.stvl_layer` | 3D 点云补充全局障碍 |

### 7.3 点云效果

正常点云：地面能扫到、高处结构能扫到、场地外无关物体不大量进入。

如果高层缺失，检查雷达姿态配置：
```
src/rc_nav/rc_nav_bringup/config/simulation/measurement_params_sim.yaml
```
当前配置：0.70m 水平倒装。

---

## 八、常见问题

| 现象 | 原因 / 解决 |
| --- | --- |
| 地图漂移严重 | 路线覆盖不足或速度太快，降低 `max_speed` |
| 建图缺高层 | 雷达高度和姿态不符合安装（当前 0.70m 水平倒装） |
| 保存 PCD 失败 | 确认使用 `lio:=fastlio`，检查 `/map_save` 服务 |
| 点云太稀 | 减小 `mid360.xacro` 中 `downsample`，或增大 `samples` |
| 点云太密卡顿 | 增大 `downsample`，或降低 `samples` |

---

## 九、关键配置文件

```
26_R2_version/
├── scripts/
│   └── auto_mapping.py
└── src/rc_nav/
    ├── rc_nav_bringup/
    │   ├── launch/bringup_sim.launch.py
    │   ├── config/simulation/
    │   │   ├── fastlio_mid360_sim.yaml
    │   │   ├── measurement_params_sim.yaml
    │   │   ├── nav2_params_sim.yaml
    │   │   └── segmentation_sim.yaml
    │   └── ...
    └── rc_simulation/
        ├── livox_laser_simulation_RO2/urdf/mid360.xacro
        └── pb_rc_simulation/world/RC_2026/RC_2026.world
```
