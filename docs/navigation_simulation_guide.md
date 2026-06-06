# 导航仿真运行指南

本文档说明如何启动仿真导航、选择定位方式、在 RViz 中标点导航。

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

## 二、定位方式总览

| 定位方式 | 依赖文件 | 适用场景 |
| --- | --- | --- |
| `slam_toolbox` | `RC_2026.posegraph`（仅 `localization:=slam_toolbox` 加载历史状态时） | 继续 slam_toolbox 建图或加载历史状态 |
| `amcl` | 2D 地图 | 使用已保存的 2D 地图定位 |
| `icp` | 3D 点云 | 3D 点云配准定位 |

> 注意：`world` 参数值需与地图文件名一致，如 `world:=RC_2026`。

---

## 三、slam_toolbox 定位

### 3.1 依赖文件

R2 当前没有默认提供 `RC_2026.posegraph`。如果只是在线建图，用 `mode:=mapping` 即可，不需要 posegraph；如果在 `mode:=nav` 下选择 `localization:=slam_toolbox`，需要先准备同名前缀的 `RC_2026.posegraph`。

### 3.2 启动命令

```bash
ros2 launch rc_nav_bringup bringup_sim.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=slam_toolbox \
  lio:=fastlio \
  scan_source:=stl \
  nav_rviz:=True \
  gazebo_gui:=True
```

没有 `src/rc_nav/rc_nav_bringup/map/RC_2026.posegraph` 时，仿真导航优先使用 `localization:=amcl` 或 `localization:=icp`。

### 3.3 RViz 操作

1. 等待 Gazebo、RViz、Nav2、LIO 和 slam_toolbox 节点稳定（约 10 秒）
2. 在 RViz 顶部工具栏点击 `2D Pose Estimate`
3. 在地图上点击机器人实际位置，按住拖动设置车头朝向
4. 选择 `Nav2 Goal`，点击目标位置并拖动设置方向

### 3.4 标点导航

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

### 3.5 命令行航点

```bash
# 发送航点
ros2 action send_goal /follow_waypoints nav2_msgs/action/FollowWaypoints \
  "{poses: [
    {header: {frame_id: 'map'}, pose: {position: {x: 0.5, y: 11.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}},
    {header: {frame_id: 'map'}, pose: {position: {x: 5.5, y: 11.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}
  ]}"

# 取消航点
ros2 service call /follow_waypoints/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

### 3.6 保存地图（可选）

如需保存当前建图结果：

```bash
# 可选：保存 posegraph（仅用于后续继续 slam_toolbox 建图或加载历史状态）
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: 'RC_2026'}}"

# 保存位置
# ~/.ros/slam_toolbox/
# ├── RC_2026.posegraph   # 可选建图状态文件，R2 常规导航不要求
# └── RC_2026.pgm        # 栅格地图
```

R2 当前常规导航依赖 `map/RC_2026.yaml`、`map/RC_2026.pgm` 和 `PCD/RC_2026.pcd`。没有 `RC_2026.posegraph` 时不要选择 `localization:=slam_toolbox` 加载历史状态，仿真静态地图定位使用 `localization:=amcl`，点云定位使用 `localization:=icp` 或 `localization:=gicp`。

### 3.7 常见问题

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
ros2 launch rc_nav_bringup bringup_sim.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=amcl \
  lio:=fastlio \
  scan_source:=stl \
  nav_rviz:=True \
  gazebo_gui:=True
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

# position是航点，orientation是航点的朝向，frame_id是航点所在坐标系，通常是map
```bash
# 发送航点
ros2 action send_goal /follow_waypoints nav2_msgs/action/FollowWaypoints \
  "{poses: [
    {header: {frame_id: 'map'}, pose: {position: {x: 0.5, y: 11.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}},
    {header: {frame_id: 'map'}, pose: {position: {x: 5.5, y: 11.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}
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
ros2 launch rc_nav_bringup bringup_sim.launch.py \
  world:=RC_2026 \
  mode:=nav \
  localization:=icp \
  lio:=fastlio \
  scan_source:=stl \
  nav_rviz:=True \
  gazebo_gui:=True
```

### 5.3 RViz 操作

1. 等待 Gazebo、ICP、Nav2、RViz 和 `/scan` 稳定（约 10-15 秒）
2. 确认 RViz 左侧 `Global Status`、`LaserScan` 为 `Ok`
3. 确认青色 `/scan` 与灰色 2D 地图边界基本贴合
4. 如机器人初始位置明显不对，点击 `2D Pose Estimate`，在地图上给出大致初始位姿
5. 等待 ICP 匹配完成后再标点导航

> 上坡时 `RobotModel` 在 RViz 中可能看起来高于 2D 地图平面，这是 3D 机器人姿态叠加到 2D 地图上的显示效果。判断导航是否正常时，优先看 `/scan`、地图、costmap 和是否到点。

### 5.4 标点导航

**单点导航：**

1. 选择 RViz 顶部 `Nav2 Goal`
2. 在可通行区域中心点击目标点，按住拖动设置车头方向
3. 目标点不要贴墙、贴障碍边缘或放在坡道边界线上
4. 观察 `Navigation 2` 面板，`Feedback` 变为 `reached` 且 `Distance remaining` 为 `0.00 m` 表示到达
5. 如果 `Recoveries` 持续增加，点击 `Cancel`，重新选择更近、更居中的目标点

**转弯或上坡导航：**

1. 不建议一次标到需要急转弯、窄通道通过或上坡后的远点
2. 先标到转弯前、坡道入口或通道中心，让机器人调整姿态
3. 到达后再标第二个点到坡上或最终目标
4. 上坡目标点的箭头方向应沿坡道或通道方向，不要横着指向墙面
5. 若车在坡口反复恢复，优先把目标点退回坡口前方，再分段通过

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
| 上坡时扫描看起来不贴模型 | 以 `/scan` 是否贴合 2D 地图为准，`RobotModel` 可能有高度显示差 |
| `Recoveries` 持续增加 | 取消当前目标，改标更近、更居中的目标点 |

---

## 六、常用参数

| 参数 | 可选值 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `world` | `RC_2026` | - | 场景文件前缀 |
| `mode` | `nav`、`mapping` | - | 导航或建图 |
| `localization` | `amcl`、`slam_toolbox`、`icp` | - | 定位方式 |
| `lio` | `fastlio`、`pointlio` | `fastlio` | LIO 算法 |
| `scan_source` | `stl`、`pointcloud` | `stl` | `/scan` 来源，推荐 `stl` |
| `nav_rviz` | `True`、`False` | `True` | 打开导航 RViz |
| `gazebo_gui` | `True`、`False` | `True` | 打开 Gazebo 界面 |

---

## 七、常用检查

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

## 八、常见问题

| 现象 | 原因 / 解决 |
| --- | --- |
| RViz 无地图 | 检查 `world` 参数与地图文件名是否匹配 |
| 定位漂移严重 | 使用 `amcl` 加载静态 2D 地图更稳定 |
| ICP 无法匹配 | 重置 `2D Pose Estimate`，确保初始位姿大致正确 |
| 导航路径不通 | 检查全局代价地图障碍物是否正确加载 |
