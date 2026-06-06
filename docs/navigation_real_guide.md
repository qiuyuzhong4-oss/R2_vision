# 实物导航运行指南

本文档说明如何在真实机器人上启动实物导航、选择定位方式、在 RViz 中标点导航。

**快速导航：**
- 雷达参数配置：参见 [lidar_real_config.md](lidar_real_config.md)
- 脚本航点导航：参见本文档第六节

---

## 零、检查雷达点云

启动导航前，先单独确认 MID360 雷达能够正常发布点云。注意：单独测试雷达和启动实车导航使用的是两个不同的 `MID360_config.json`，两个文件中的雷达 IP 都要和当前雷达一致。

相关文件位置如下：

```text
26_R2_version/
└── src/
    └── rc_nav/
        ├── rc_driver/
        │   └── livox_ros_driver2/
        │       └── src/
        │           ├── config/
        │           │   └── MID360_config.json          # 单独测试雷达点云使用
        │           └── launch/
        │               └── rviz_MID360_launch.py
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── MID360_config.json              # bringup_real.launch.py 使用
```

1. 分别打开这两个 `MID360_config.json`，确认 `lidar_configs` 中的 `ip` 与当前雷达一致。一般将雷达机身码最后两位填到 IP 末尾，例如最后两位是 `76`，则填写 `192.168.1.176`：

```text
26_R2_version/src/rc_nav/
├── rc_driver/
│   └── livox_ros_driver2/
│       └── src/
│           └── config/
│               └── MID360_config.json
└── rc_nav_bringup/
    └── config/
        └── reality/
            └── MID360_config.json
```

```json
"lidar_configs" : [
  {
    "ip" : "192.168.1.176",
    "pcl_data_type" : 1,
    "pattern_mode" : 0,
    "extrinsic_parameter" : {
      "roll": 0.0,
      "pitch": 45.0,
      "yaw": 90.0,
      "x": 0,
      "y": 0,
      "z": 0
    }
  }
]
```

2. 如果修改配置后还没有编译过驱动，在工作空间根目录编译：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select livox_ros_driver2 rc_nav_bringup
```

3. 新开终端，启动 MID360 点云检查：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
```

正常情况下，RViz 中应看到持续刷新的雷达点云。若没有点云，优先检查雷达供电、网线连接、主机网口 IP 和两个 `MID360_config.json` 中的雷达 IP。

**可选：FAST-LIO 单独建图**

如需单独使用 FAST-LIO 进行 3D 建图（不使用导航），可使用以下命令：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fast_lio mapping.launch.py
```

建图完成后，保存点云地图：

```bash
# 保存 PCD 点云地图
ros2 service call /fast_lio/save_pcd std_srvs/srv/Trigger
```

> 注意：通常实机导航使用 `bringup_real.launch.py`，它已内置了 LIO 功能，无需单独启动 FAST-LIO。

4. 单独测试正常后，再启动实车导航：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rc_nav_bringup bringup_real.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=icp \
  lio:=fastlio \
  nav_rviz:=True
```

如果 RViz 只显示原地图、`Global Status` 为 Error、`Navigation/Localization` 为 unknown，先检查实车导航使用的雷达话题是否有发布者：

```bash
ros2 topic info /livox/lidar/pointcloud -v
ros2 topic hz /livox/lidar/pointcloud
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

正常情况下，`/livox/lidar/pointcloud`、`/livox/lidar` 和 `/livox/imu` 都应有发布者并持续刷新。若发布者数量为 0，说明导航启动没有连上雷达，优先回到上面的两个 `MID360_config.json` 检查 IP。

---

## 一、编译

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 二、定位方式总览

| 定位方式 | 依赖文件 | 适用场景 |
| --- | --- | --- |
| `slam_toolbox` | `RC_2026.posegraph`（仅 `localization:=slam_toolbox` 加载历史状态时） | 继续 slam_toolbox 建图或加载历史状态 |
| `amcl` | 2D 地图 | 使用已保存的 2D 地图定位 |
| `icp` | 3D 点云 | 3D 点云配准定位 |

---

## 三、slam_toolbox 定位

### 3.1 依赖文件

R2 当前没有默认提供 `RC_2026.posegraph`。如果只是在线建图，用 `mode:=mapping` 即可，不需要 posegraph；如果在 `mode:=nav` 下选择 `localization:=slam_toolbox`，需要先准备同名前缀的 `RC_2026.posegraph`。

### 3.2 扫描建图与 2D 障碍物识别

1. 实机扫描建图使用的数据链路

```text
/livox/lidar/pointcloud
  -> linefit_ground_segmentation_ros
  -> /segmentation/obstacle
  -> pointcloud_to_laserscan
  -> /scan
  -> slam_toolbox / Nav2 local_costmap / RViz
```

实机通过扫描建图时，2D 地图和本地避障使用的核心数据不是原始点云，而是处理后的 `/scan`。如果 `/scan` 不稳定、方向不对、障碍物缺失或地面被识别成障碍物，建图和导航都会受到影响。

2. 相关文件位置

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            ├── launch/
            │   └── bringup_real.launch.py
            ├── config/
            │   └── reality/
            │       ├── segmentation_real.yaml
            │       ├── mapper_params_online_async_real.yaml
            │       └── nav2_params_real.yaml
```

3. 启动实机扫描建图

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rc_nav_bringup bringup_real.launch.py \
  world:=RC_2026 \
  mode:=mapping \
  lio:=fastlio \
  nav_rviz:=True \
  lio_rviz:=True
```

4. 地面与障碍物分割参数

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── segmentation_real.yaml
```

这个文件决定哪些点属于地面、哪些点会进入 `/segmentation/obstacle`。扫描建图时如果地面被识别成障碍物，或者低矮障碍物被当成地面过滤掉，优先改这里。

- `input_topic: /livox/lidar/pointcloud`：输入的 MID360 点云。
- `obstacle_output_topic: segmentation/obstacle`：输出给 2D scan 和 Nav2 使用的障碍物点云。
- `ground_output_topic: segmentation/ground`：输出地面点云，调试时可在 RViz 中显示。
- `sensor_height: 0.52`：雷达离地高度，实车安装高度变了必须同步修改。
- `gravity_aligned_frame: ""`：使用传感器自身坐标系作为地面分割参考；当前 R2 外参下保持为空。
- `r_min: 0.2`、`r_max: 17.5`：参与地面分割的最近、最远距离。
- `max_dist_to_line: 0.06`：点到拟合地面线的最大距离，越大越容易被归为地面。
- `min_slope: -0.4`、`max_slope: 0.4`：允许的地面坡度范围。
- `max_fit_error: 0.05`：地面线拟合误差上限。
- `long_threshold: 1.0`：相邻点距离超过该值后按长间隔处理。
- `max_long_height: 0.1`：长间隔点允许的高度变化。
- `max_start_height: 0.5`：新地面线起点允许的高度差。
- `n_bins: 120`、`n_segments: 360`：径向和角向分割精度。
- `visualize: false`：调试地面分割时可临时改成 `true`。

5. 障碍物点云转 2D `/scan` 参数

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── launch/
                └── bringup_real.launch.py
```

对应节点是 `bringup_pointcloud_to_laserscan_node`，它把 `/segmentation/obstacle` 直接转成 `/scan`。需要调整的参数在 launch 文件里：

```python
'target_frame': 'livox_frame',
'min_height': -1.0,
'max_height': 0.1,
'angle_min': -3.14159,
'angle_max': 3.14159,
'angle_increment': 0.0043,
'scan_time': 0.3333,
'range_min': 0.45,
'range_max': 17.5,
'use_inf': True,
```

- `target_frame`：转换 scan 时使用的坐标系，当前为 `livox_frame`。
- `min_height`、`max_height`：只取该高度范围内的障碍物点生成 2D scan；注意这里是 `livox_frame` 下的高度范围。
- `angle_min`、`angle_max`：2D scan 的水平角度范围。
- `angle_increment`：角分辨率，值越小 scan 越密，计算量也越大。
- `scan_time`：一帧 LaserScan 的时间参数。
- `range_min`、`range_max`：2D scan 的最近、最远有效距离。
- `use_inf`、`inf_epsilon`：无障碍方向是否输出 `inf`，Nav2 清障通常需要保持 `true`。

6. `/scan` 输出

当前 R2 外参下，`pointcloud_to_laserscan` 直接发布 `/scan`，不再启用旧倒装方案里的 `/scan_raw -> /scan` 180 度角度补偿。

7. slam_toolbox 建图参数

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── mapper_params_online_async_real.yaml
```

- `scan_topic: /scan`：slam_toolbox 建图使用的 LaserScan。
- `resolution: 0.05`：栅格地图分辨率。
- `max_laser_range: 20.0`：建图使用的最大激光距离，应不小于 `/scan` 的 `range_max`。
- `minimum_time_interval: 0.5`：两次处理 scan 的最小时间间隔。
- `minimum_travel_distance: 0.5`：移动超过该距离才更新匹配。
- `minimum_travel_heading: 0.5`：转动超过该角度才更新匹配。
- `scan_buffer_size: 10`：scan matching 使用的缓存数量。
- `do_loop_closing: true`：是否开启回环。

建图重影或墙体发虚时，先检查 `/scan` 是否稳定，再调整 `minimum_time_interval`、`minimum_travel_distance`、`minimum_travel_heading` 和回环相关参数。

8. Nav2 避障参数

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── nav2_params_real.yaml
```

本地代价地图使用 `/scan` 做 2D 障碍物识别：

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      obstacle_layer:
        observation_sources: scan
        scan:
          topic: /scan
          raytrace_max_range: 6.0
          obstacle_max_range: 6.0
          obstacle_min_range: 0.1
          max_obstacle_height: 2.0
          clearing: true
          marking: true
          inf_is_valid: true
          data_type: "LaserScan"
```

- `topic: /scan`：本地避障使用的 scan。
- `obstacle_max_range: 6.0`：标记障碍物的最大距离。
- `obstacle_min_range: 0.1`：标记障碍物的最小距离。
- `raytrace_max_range: 6.0`：清除自由空间的最大距离。
- `max_obstacle_height: 2.0`：LaserScan 障碍物最大高度限制。
- `clearing: true`、`marking: true`：是否清除自由空间、是否标记障碍。
- `inf_is_valid: true`：是否把 LaserScan 的 `inf` 当作可清障的有效射线。
- `inflation_radius`：障碍物膨胀半径，机器人离障碍太近或绕不开时调整。

全局代价地图当前还通过 `stvl_layer` 直接读取 `/segmentation/obstacle` 做 3D 障碍物标记。如果导航时全局地图障碍物异常，也要同时检查 `global_costmap.stvl_layer.livox_mark` 和 `livox_clear` 下面的 `obstacle_range`、`min_obstacle_height`、`max_obstacle_height`、`voxel_size` 等参数。

9. 按现象调整参数

- 地面大量进入 `/segmentation/obstacle`：确认 `sensor_height` 与实车一致，确认 `gravity_aligned_frame` 与当前外参一致，再适当增大 `max_dist_to_line` 或放宽 `min_slope` / `max_slope`。
- 低矮障碍物被滤掉：适当减小 `max_dist_to_line`，减小 `max_long_height`，检查 `sensor_height` 是否填高了。
- `/segmentation/obstacle` 有点，但 `/scan` 很少：检查 `min_height` / `max_height` 是否把点过滤掉；在 RViz 中同时显示 `livox_frame` 和障碍物点云。
- 低矮障碍物进不了 `/scan`：先确认分割没有把它归为地面，再放宽 `min_height` / `max_height`。
- 远处障碍物进不了 `/scan`：同时增大 `segmentation_real.yaml` 的 `r_max` 和 `bringup_real.launch.py` 里的 `range_max`。
- 近处车体噪声太多：增大 `r_min`，必要时同步增大 `range_min`。
- `/scan` 整体方向不对：先检查 `measurement_params_real.yaml`、`MID360_config.json` 和 `pointcloud_to_laserscan` 参数。
- scan 太稀疏：适当减小 `angle_increment`。

10. 检查步骤

```bash
# 1. 原始点云是否正常
ros2 topic hz /livox/lidar/pointcloud

# 2. 地面分割后的障碍物点云是否正常
ros2 topic hz /segmentation/obstacle

# 3. 点云转 LaserScan 是否正常
ros2 topic hz /scan
ros2 topic echo /scan --once

# 4. 雷达坐标系是否存在
ros2 run tf2_ros tf2_echo base_link livox_frame
```

RViz 中建议同时显示：

```text
Fixed Frame: map 或 odom
PointCloud2: /segmentation/obstacle
LaserScan: /scan
Map: /map
TF: base_link、livox_frame
```

11. 参数生效方式

- 只改 `segmentation_real.yaml`、`mapper_params_online_async_real.yaml`、`nav2_params_real.yaml`：重新启动 launch 即可生效。
- 改 `bringup_real.launch.py`：在 `--symlink-install` 编译后通常只需重新启动 launch。

### 3.3 启动命令

```bash
ros2 launch rc_nav_bringup bringup_real.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=slam_toolbox \
  lio:=fastlio \
  nav_rviz:=True
```

没有 `src/rc_nav/rc_nav_bringup/map/RC_2026.posegraph` 时，实机导航优先使用 `localization:=icp`；`world` 默认值为 `RC_2026`。

### 3.4 RViz 操作

1. 等待 LIO、slam_toolbox 和 Nav2 节点稳定（约 10 秒）
2. 在 RViz 顶部工具栏点击 `2D Pose Estimate`
3. 在地图上点击机器人实际位置，按住拖动设置车头朝向
4. 选择 `Nav2 Goal`，点击目标位置并拖动设置方向

### 3.5 标点导航

**单点导航：**

1. 选择 RViz 顶部 `Nav2 Goal`
2. 在可通行区域中心点击目标点，按住拖动设置车头方向
3. 目标点不要贴墙、贴障碍边缘或放在狭窄通道边界线上
4. 观察 `Navigation 2` 面板，`Feedback` 变为 `reached` 且 `Distance remaining` 为 `0.00 m` 表示到达
5. 如需取消，点击 `Navigation 2` 面板的 `Cancel`

**转弯或窄通道导航：**

1. 不建议一次标到需要急转弯或穿过窄通道后的远点
2. 先标到转弯前或通道入口中心，让机器人调整姿态
3. 到达后再标第二个点到最终目标
4. 目标箭头方向尽量沿通道方向，不要指向墙面或障碍物
5. 如果 `Recoveries` 持续增加，取消当前目标，重新选择更近、更居中的目标点

**多航点导航：**

1. 打开 RViz 顶部 `Panels` 菜单（RViz 窗口顶部工具栏），点击 `Navigation 2`（面板下拉菜单中找到）
2. 在左侧/下方弹出的 Navigation 2 面板中，点击 `Waypoint / Nav Through Poses Mode`（切换为航点模式）
3. 使用顶部工具栏的 `Nav2 Goal`，依次点击地图上多个目标点
4. 航点尽量放在直线通道中心、转弯前后和最终目标附近
5. 在 Navigation 2 面板中点击 `Start` 开始执行，观察 `Recoveries` 和剩余距离

### 3.6 命令行航点

```bash
# 发送航点
ros2 action send_goal /follow_waypoints nav2_msgs/action/FollowWaypoints \
  "{poses: [
    {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}},
    {header: {frame_id: 'map'}, pose: {position: {x: 3.0, y: 4.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}
  ]}"

# 取消航点
ros2 service call /follow_waypoints/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

### 3.7 保存地图（可选）

如需保存当前建图结果：

```bash
# 可选：保存 posegraph（仅用于后续继续 slam_toolbox 建图或加载历史状态）
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: 'RC_2026'}}"

# 保存位置
# ~/.ros/slam_toolbox/
# ├── RC_2026.posegraph   # 可选建图状态文件，R2 常规导航不要求
# └── RC_2026.pgm        # 栅格地图
```

R2 当前实机导航默认不依赖 `RC_2026.posegraph`。常规流程用 `RC_2026.yaml/.pgm` 做静态定位，或用 `RC_2026.pcd` 配合 ICP/GICP 做定位；只有选择 `localization:=slam_toolbox` 且需要加载历史建图状态时，才需要额外准备这个文件。

### 3.8 常见问题

| 问题 | 解决 |
| --- | --- |
| 定位漂移 | 重置 `2D Pose Estimate` |
| `Recoveries` 持续增加 | 取消当前目标，改标更近、更居中的目标点 |

---

## 四、amcl 定位

### 4.1 依赖文件

```
26_R2_version/src/rc_nav/rc_nav_bringup/
└── map/
    ├── RC_2026.yaml   # 2D 地图元数据
    └── RC_2026.pgm    # 2D 栅格地图
```

如无地图文件，请先参考 [建图流程指南](navigation_map_guide.md) 进行建图。

### 4.2 启动命令

```bash
ros2 launch rc_nav_bringup bringup_real.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=amcl \
  lio:=fastlio \
  nav_rviz:=True
```

### 4.3 RViz 操作

1. 等待所有节点启动稳定（约 10 秒）
2. 点击 `2D Pose Estimate` 标定初始位姿
3. 点击地图上机器人实际位置，拖动设置车头朝向
4. 等待粒子收敛（绿色点聚拢）
5. 使用 `Nav2 Goal` 设置目标点

### 4.4 标点导航

**单点导航：**

1. 选择 RViz 顶部 `Nav2 Goal`
2. 在可通行区域中心点击目标点，按住拖动设置车头方向
3. 目标点不要贴墙、贴障碍边缘或放在狭窄通道边界线上
4. 观察 `Navigation 2` 面板，`Feedback` 变为 `reached` 且 `Distance remaining` 为 `0.00 m` 表示到达
5. 如需取消，点击 `Navigation 2` 面板的 `Cancel`

**转弯或窄通道导航：**

1. 不建议一次标到需要急转弯或穿过窄通道后的远点
2. 先标到转弯前或通道入口中心，让机器人调整姿态
3. 到达后再标第二个点到最终目标
4. 目标箭头方向尽量沿通道方向，不要指向墙面或障碍物
5. 如果 `Recoveries` 持续增加，取消当前目标，重新选择更近、更居中的目标点

**多航点导航：**

1. 打开 RViz 顶部 `Panels` 菜单（RViz 窗口顶部工具栏），点击 `Navigation 2`（面板下拉菜单中找到）
2. 在左侧/下方弹出的 Navigation 2 面板中，点击 `Waypoint / Nav Through Poses Mode`（切换为航点模式）
3. 使用顶部工具栏的 `Nav2 Goal`，依次点击地图上多个目标点
4. 航点尽量放在直线通道中心、转弯前后和最终目标附近
5. 在 Navigation 2 面板中点击 `Start` 开始执行，观察 `Recoveries` 和剩余距离

### 4.5 常见问题

| 问题 | 解决 |
| --- | --- |
| 粒子不收敛 | 保持机器人静止，等待 5-10 秒 |
| 定位漂移 | 重置 `2D Pose Estimate` |
| `Recoveries` 持续增加 | 取消当前目标，改标更近、更居中的目标点 |

### 4.6 命令行航点

```bash
# 发送航点
ros2 action send_goal /follow_waypoints nav2_msgs/action/FollowWaypoints \
  "{poses: [
    {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}},
    {header: {frame_id: 'map'}, pose: {position: {x: 3.0, y: 4.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}
  ]}"

# 取消航点
ros2 service call /follow_waypoints/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

---

## 五、icp 定位

### 5.1 依赖文件

```
26_R2_version/src/rc_nav/rc_nav_bringup/
└── PCD/
    └── RC_2026.pcd   # 3D 点云地图
```

如无 PCD 文件，请先参考 [建图流程指南](navigation_map_guide.md) 进行 3D 建图。

### 5.2 启动命令

```bash
ros2 launch rc_nav_bringup bringup_real.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=icp \
  lio:=fastlio \
  nav_rviz:=True 

```

### 5.3 RViz 操作

1. 等待 ICP 节点和 LIO 节点稳定（约 10-15 秒）
2. 确认 RViz 左侧 `Global Status`、`LaserScan` 为 `Ok`
3. 确认实时 `/scan` 与地图边界基本贴合
4. 点击 `2D Pose Estimate` 设置初始位姿（ICP 需要大致对准）
5. 等待 ICP 匹配成功（控制台无报错）

### 5.4 标点导航

**单点导航：**

1. 选择 RViz 顶部 `Nav2 Goal`
2. 在可通行区域中心点击目标点，按住拖动设置车头方向
3. 目标点不要贴墙、贴障碍边缘或放在狭窄通道边界线上
4. 观察 `Navigation 2` 面板，`Feedback` 变为 `reached` 且 `Distance remaining` 为 `0.00 m` 表示到达
5. 如需取消，点击 `Navigation 2` 面板的 `Cancel`

**转弯或窄通道导航：**

1. 不建议一次标到需要急转弯或穿过窄通道后的远点
2. 先标到转弯前或通道入口中心，让机器人调整姿态
3. 到达后再标第二个点到最终目标
4. 目标箭头方向尽量沿通道方向，不要指向墙面或障碍物
5. 如果 `Recoveries` 持续增加，取消当前目标，重新选择更近、更居中的目标点

**多航点导航：**

1. 打开 RViz 顶部 `Panels` 菜单（RViz 窗口顶部工具栏），点击 `Navigation 2`（面板下拉菜单中找到）
2. 在左侧/下方弹出的 Navigation 2 面板中，点击 `Waypoint / Nav Through Poses Mode`（切换为航点模式）
3. 使用顶部工具栏的 `Nav2 Goal`，依次点击地图上多个目标点
4. 航点尽量放在直线通道中心、转弯前后和最终目标附近
5. 在 Navigation 2 面板中点击 `Start` 开始执行，观察 `Recoveries` 和剩余距离

### 5.5 常见问题

| 问题 | 解决 |
| --- | --- |
| ICP 匹配失败 | 重置 `2D Pose Estimate`，确保初始位姿大致正确 |
| 定位漂移 | 检查 PCD 文件是否与当前场地匹配 |
| 单点绕弯失败 | 拆成转弯前和转弯后的两个目标点 |
| `Recoveries` 持续增加 | 取消当前目标，改标更近、更居中的目标点 |

---

## 六、脚本航点导航

`scripts/rc26_nav.py` 用于按 YAML 文件顺序执行实机航点。航点不要写在 Python 脚本里，统一写在下面这个文件：

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── waypoints/
                └── RC_2026.yaml
```

### 6.1 航点文件写法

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

  - name: point_2
    x: 2.0
    y: 6.94
    yaw_deg: -90.0
    speed: 0.35
    wait_time: 0.0
```

字段说明：

- `frame_id`：目标点坐标系，实机导航通常使用 `map`。
- `speed`：默认速度上限，单位 `m/s`。
- `wait_time`：默认到点等待时间，单位 `s`。
- `waypoints`：按顺序执行的航点列表。
- `name`：航点名称，只用于日志显示。
- `x`、`y`：地图坐标，单位 `m`，每个航点必须填写。
- `yaw`：到点朝向，单位 `rad`。
- `yaw_deg`：到点朝向，单位 `deg`；如果同一个航点同时写 `yaw` 和 `yaw_deg`，优先使用 `yaw_deg`。
- `speed`：单个航点速度上限，单位 `m/s`；不写则使用文件开头的默认 `speed`。
- `wait_time`：单个航点到点后的等待时间，单位 `s`；不写则使用文件开头的默认 `wait_time`。

### 6.2 检查航点

修改 YAML 后，先只打印航点，不发送导航目标：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/rc26_nav.py \
  --waypoints-file src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml \
  --list-only
```

如果输出中的 `x`、`y`、`yaw`、`speed`、`wait` 都符合预期，再启动实机导航。

### 6.3 执行航点

先按前面章节启动 `bringup_real.launch.py`，确认 Nav2 已就绪，再新开终端运行：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/rc26_nav.py \
  --waypoints-file src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml
```

如需临时用同一个速度跑完整组航点，可用 `--speed` 覆盖 YAML 中所有航点速度：

```bash
python3 scripts/rc26_nav.py \
  --waypoints-file src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml \
  --speed 0.30
```

脚本默认最大允许速度为 `1.2 m/s`，超过会直接报错。如需调整保护上限：

```bash
python3 scripts/rc26_nav.py \
  --waypoints-file src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml \
  --max-speed 0.8
```

### 6.4 使用注意

- 该脚本会逐个向 Nav2 的 `/navigate_to_pose` action 发送目标点，不依赖 `/follow_waypoints` action。
- 每个航点执行前会向 `/speed_limit` 发布当前航点速度，脚本退出时默认清除速度限制。
- 某个航点失败时默认停止执行；如需失败后继续执行后续航点，添加 `--continue-on-failure`。
- 坐标必须来自当前导航地图的 `map` 坐标系，建议先在 RViz 中用 `Nav2 Goal` 验证目标点可达，再写入 YAML。
- 航点尽量放在通道中心、转弯前后和最终目标附近，不要贴墙或贴障碍物边缘。

---

## 七、常用参数

| 参数 | 可选值 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `world` | `RC_2026` | `RC_2026` | 场景/地图文件前缀 |
| `mode` | `nav`、`mapping` | - | 导航或建图 |
| `localization` | `amcl`、`slam_toolbox`、`icp` | - | 定位方式 |
| `lio` | `fastlio`、`pointlio` | `fastlio` | LIO 算法 |
| `nav_rviz` | `True`、`False` | `True` | 打开导航 RViz |

---

## 八、常用检查

```bash
# Nav2 节点是否启动
ros2 node list | grep -E "controller|planner|bt_navigator|waypoint"

# /scan 是否正常
ros2 topic hz /scan

# 导航速度是否发布
ros2 topic info /cmd_vel -v

# 导航 action 是否存在
ros2 action list | grep -E "navigate|waypoint"
```

---

## 九、常见问题

| 现象 | 原因 / 解决 |
| --- | --- |
| 雷达点云无输出 | 检查 Livox 雷达连接和驱动状态 |
| 定位漂移严重 | 使用 `amcl` 加载静态 2D 地图更稳定 |
| ICP 无法匹配 | 重置 `2D Pose Estimate`，确保初始位姿大致正确 |
| 导航路径不通 | 检查全局代价地图障碍物是否正确加载 |

---

## 十、关键配置文件

```
26_R2_version/src/rc_nav/rc_nav_bringup/
└── config/
    └── reality/
        ├── measurement_params_real.yaml   # 雷达-IMU 安装位置（外参）
        ├── fastlio_mid360_real.yaml      # LIO 算法参数（包含雷达-IMU 外参）
        ├── icp_registration_real.yaml     # ICP 实物定位参数
        ├── MID360_config.json             # 实物导航启动使用的 Livox 雷达配置
        ├── segmentation_real.yaml         # 地面分割参数
        ├── mapper_params_online_async_real.yaml # 实机扫描建图参数
        └── nav2_params_real.yaml          # Nav2 导航参数

26_R2_version/src/rc_nav/rc_driver/livox_ros_driver2/
└── src/
    └── config/
        └── MID360_config.json            # 单独测试雷达点云使用的 Livox 雷达配置

26_R2_version/src/rc_nav/rc_nav_bringup/
└── waypoints/
    └── RC_2026.yaml                     # 实机航点文件
```

---

## 十一、2D扫描建图不理想的原因排查

相关配置文件如下：

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            ├── launch/
            │   └── bringup_real.launch.py           # pointcloud_to_laserscan 参数
            ├── config/
            │   └── reality/
            │       ├── segmentation_real.yaml       # 地面分割参数
            │       └── mapper_params_online_async_real.yaml  # slam_toolbox 参数
```

### 1. 地面分割参数 (`segmentation_real.yaml`)

- **`sensor_height: 0.52`**：雷达离地高度，**必须与实际安装高度一致**，否则地面和障碍物会误判。
- **`max_dist_to_line: 0.06`**：点到拟合地面线的最大距离，太小→地面被误判为障碍物（墙体发虚）；太大→低矮障碍被漏掉。
- **`min_slope: -0.4` / `max_slope: 0.4`**：允许的地面坡度范围，地面坡度大时会误判。
- **`r_min: 0.2` / `r_max: 17.5`**：参与地面分割的最近/最远距离，影响近处噪声和远处点云。
- **`gravity_aligned_frame: ""`**：地面分割参考坐标系，配置错误会导致完全错误。

### 2. 点云转2D激光 (`bringup_real.launch.py`)

- **`min_height: -1.0` / `max_height: 0.1`**：**高度范围太窄**，只取了贴近地面的点，低处和高处障碍物丢失。
- **`range_min: 0.45` / `range_max: 17.5`**：近处噪声或远处点被截断。
- **`angle_increment: 0.0043`**：**scan太稀疏**，角分辨率太大。

### 3. slam_toolbox建图参数

- **`resolution: 0.05`**：地图分辨率，太低→细节丢失；太高→计算量大。
- **`max_laser_range: 20.0`**：建图使用的最大激光距离，应与scan的range_max匹配。
- **`minimum_time_interval: 0.5`**：两次处理scan的最小时间间隔，**太大→快速移动时轨迹漂移**。
- **`minimum_travel_distance: 0.5`**：移动超过该距离才更新匹配，**太大→短距离移动不更新**。
- **`minimum_travel_heading: 0.5` (≈28.6°)**：转动超过该角度才更新匹配，**太大→原地转动不更新**。
- **`do_loop_closing: true`**：是否开启回环，参数不当会导致**重影**。

### 4. 常见现象与原因

- **墙体发虚/重影** → `max_dist_to_line` 太小；`do_loop_closing` 参数不当；scan不稳定
- **地图偏移/漂移** → scan不连续；`minimum_travel_distance` 太大
- **地面变成黑色障碍物** → `sensor_height` 配置错误；`max_dist_to_line` 太小
- **低矮障碍物消失** → `max_height` 太低；`max_dist_to_line` 太大
- **scan只有部分方向有数据** → `min_height/max_height` 高度过滤问题
- **远处建图模糊** → `max_laser_range` 太小

### 5. 最优先检查项

1. **`sensor_height` 是否与实际安装高度一致**
2. **`/scan` 在RViz中是否稳定、方向正确、障碍物清晰**
3. **`/segmentation/obstacle` 中地面点是否过多**
4. **`min_height/max_height` 是否覆盖了需要识别的障碍物高度范围**

---

## 十二、导航参数调节指南

当建图效果好但导航效果不好时，问题通常在 Nav2 配置。相关配置文件如下：

```text
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── nav2_params_real.yaml
```

### 1. 速度参数

- **`max_vel_x: 1.2`**：最大前进速度，室内通常设 0.3-0.8。
- **`max_vel_y: 1.2`**：最大侧向速度，全向机器人可调。
- **`max_vel_x_backwards: 1.2`**：最大后退速度，一般设与前进速度相近。
- **`acc_lim_x: 1.2`**：平移加速度，室内设 0.3-0.8 更稳。
- **`acc_lim_theta: 0.0`**：角加速度，设为 0 会关闭旋转，需开启可设 0.5-1.0。

### 2. 避障参数

- **`inflation_radius: 0.6`**（局部）、**`inflation_radius: 0.7`**（全局）：障碍物膨胀半径，**绕不过障碍时增大**。
- **`min_obstacle_dist: 0.25`**：障碍物最小安全距离，增大到 0.3-0.5 更安全。
- **`cost_scaling_factor: 5.0`**（局部）、**`cost_scaling_factor: 8.0`**（全局）：膨胀衰减系数，增大=膨胀区域变小。
- **`include_costmap_obstacles: True`**：是否使用代价地图障碍物，设为 False 可忽略部分误检。

### 3. 目标容差

- **`xy_goal_tolerance: 0.4`**：到达目标的xy容差，小车设 0.15-0.25。
- **`yaw_goal_tolerance: 6.28`**：到达目标的角容差，一般设 0.1-0.3。

### 4. 障碍物检测

- **`raytrace_max_range: 6.0`**：清障距离，室内可增大到 8-10。
- **`obstacle_max_range: 6.0`**：障碍物标记距离，与 raytrace 保持一致。
- **`obstacle_min_range: 0.1`**：近处障碍物过滤，**车体噪声多时增大**。
- **`max_obstacle_height: 2.0`**：障碍物最大高度，室内一般设 0.5-1.0。
- **`robot_radius: 0.43`**：机器人半径，**必须与实际匹配**。
- **`width: 5` / `height: 5`**：局部地图范围，狭窄环境可减小到 3。

### 5. 3D障碍物 (stvl_layer)

- **`obstacle_range: 3.0`**：障碍物检测范围，近处标记太密可减小。
- **`min_obstacle_height: 0.2`**：最小障碍物高度，**低矮障碍漏检可减小**。
- **`max_obstacle_height: 2.0`**：最大障碍物高度，高处障碍可增大。
- **`voxel_size: 0.05`**：体素大小，影响内存和精度。

### 6. 控制器频率

- **`controller_frequency: 20.0`**：控制频率，室内设 10-15 更稳定。
- **`movement_time_allowance: 10.0`**：超时时间，慢速机器人需增大。

### 7. 恢复行为

- **`max_rotational_vel: 3.0`**：旋转恢复速度，室内可减小到 1.0。

### 8. 常见问题与调节

- **绕不过障碍物** → 增大 `inflation_radius`（局部+全局）
- **贴着墙走** → 增大 `inflation_radius`
- **撞到障碍物** → 调 `obstacle_max_range`、`min_obstacle_dist`
- **部分区域无法通行** → 检查全局代价地图配置
- **到达目标附近但不停止** → 调 `xy_goal_tolerance`
- **原地转圈** → 目标点方向沿通道方向设置
- **窄通道过不去** → 减小 `inflation_radius`；调 `max_vel_x`
- **动态障碍绕不过** → 增大 `raytrace_max_range`
- **启动后不移动** → 降低 `controller_frequency`
- **速度很慢** → 调 `max_vel_x`、`acc_lim_x`
- **目标点周围绕圈** → 目标点放在通道中心

### 9. 调节优先级

1. **先调** `inflation_radius`（局部+全局）
2. **再调** `robot_radius`
3. **调** `min_obstacle_dist`
4. **调** `obstacle_min_range`
5. **最后调** `max_vel_x` / `acc_lim_x`

修改 `nav2_params_real.yaml` 后，重新启动 launch 即可生效。
