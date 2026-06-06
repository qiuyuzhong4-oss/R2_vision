# 雷达参数配置指南

本文档详细说明实物机器人上雷达的安装参数配置，包括高度、角度、外参等。

---

## 一、文件路径总览

```
26_R2_version/
└── src/
    └── rc_nav/
        ├── rc_driver/
        │   └── livox_ros_driver2/
        │       └── src/
        │           ├── config/
        │           │   └── MID360_config.json          # 单独测试雷达使用
        │           └── launch/
        │               └── rviz_MID360_launch.py
        └── rc_nav_bringup/
            ├── launch/
            │   └── bringup_real.launch.py              # 导航启动文件
            ├── urdf/
            │   └── r2_robot_real.xacro                 # 机器人 URDF 模型
            └── config/
                └── reality/
                    ├── measurement_params_real.yaml        # 雷达安装位置/角度
                    ├── fastlio_mid360_real.yaml            # LIO 算法参数
                    ├── pointlio_mid360_real.yaml           # Point-LIO 参数
                    ├── MID360_config.json                   # 导航使用的雷达配置
                    ├── segmentation_real.yaml               # 地面分割参数
                    ├── nav2_params_real.yaml               # Nav2 导航参数
                    └── mapper_params_online_async_real.yaml # slam_toolbox 参数
```

---

## 二、雷达安装位置配置

### 2.1 需要修改的文件

| 文件 | 作用 |
| --- | --- |
| `measurement_params_real.yaml` | 雷达相对车体中心的位置和角度 |
| `r2_robot_real.xacro` | URDF 模型中的雷达可视化位置 |

> 两个文件中的 xyz 和 rpy 值必须保持一致。

### 2.2 measurement_params_real.yaml

**文件位置：**

```
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── measurement_params_real.yaml
```

**配置内容：**

```yaml
base_link2livox_frame:
  xyz: "0.11 0.35 0.52"   # 雷达相对车体中心的偏移量 (x y z)，单位：米
  rpy: "0.0 0.0 0.0"      # 雷达安装角度 (roll pitch yaw)，单位：弧度
```

### 2.3 r2_robot_real.xacro

**文件位置：**

```
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── urdf/
                └── r2_robot_real.xacro
```

**配置内容：**

```xml
<!-- Livox-Mid360 外参 -->
<xacro:arg name="xyz" default="0.11 0.35 0.52" />
<xacro:arg name="rpy" default="0.0 0.0 0.0" />
```

### 2.4 坐标系统说明

```
俯视图（车体）：
        ↑
      [Y]
        |
        |
   ←────●────→ [X]
   前   |   后
        |
      [Y]

xyz 参数含义：
- x: 雷达相对车体中心的前后偏移（正值为向前，负值为向后）
- y: 雷达相对车体中心的左右偏移（正值为向左，负值为向右）
- z: 雷达相对车体中心的高度（正值向上）

当前 R2 实车安装：x=0.11, y=0.35 (偏左 35cm), z=0.52 (高度 52cm)
```

### 2.5 常见配置示例

| 安装方式 | xyz | rpy |
| --- | --- | --- |
| 当前（R2 实车） | `"0.11 0.35 0.52"` | `"0.0 0.0 0.0"` |
| 水平朝上，偏高 | `"0.0 0.09 0.70"` | `"3.1415926 0.0 0.0"` |
| 水平朝上，降低 | `"0.0 0.09 0.50"` | `"3.1415926 0.0 0.0"` |
| 水平朝上，偏右安装 | `"0.0 -0.09 0.70"` | `"3.1415926 0.0 0.0"` |
| 水平朝下（倒装） | `"0.0 0.09 0.70"` | `"0.0 0.0 0.0"` |

---

## 三、雷达安装角度配置

### 3.1 文件位置

```
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── measurement_params_real.yaml
```

> 注意：雷达安装角度与位置配置在同一个文件中，通过 `rpy` 参数设置。

### 3.2 rpy 角度说明

| 角度参数 | 旋转轴 | 说明 |
| --- | --- | --- |
| rpy[0] (roll) | X 轴 | 雷达绕 X 轴旋转，180° 表示雷达朝上安装 |
| rpy[1] (pitch) | Y 轴 | 雷达绕 Y 轴旋转 |
| rpy[2] (yaw) | Z 轴 | 雷达绕 Z 轴旋转，影响雷达朝向 |

### 3.3 角度与弧度对照

| 角度 | 弧度 |
| --- | --- |
| 0° | 0.0 |
| 90° | 1.5708 |
| 180° | 3.1415926 |
| 270° | 4.7124 |

### 3.4 常见安装角度

| 安装方式 | rpy 值 | 说明 |
| --- | --- | --- |
| 当前（R2 实车） | `"0.0 0.0 0.0"` | roll=0° |
| 水平朝上 | `"3.1415926 0.0 0.0"` | roll=180° |
| 水平朝下（倒装） | `"0.0 0.0 0.0"` | roll=0° |
| 前倾 15° | `"3.1415926 -0.2618 0.0"` | pitch=-15° |
| 后仰 15° | `"3.1415926 0.2618 0.0"` | pitch=15° |
| 左偏 45° | `"3.1415926 0.0 0.7854"` | yaw=45° |

---

## 四、LIO 算法外参配置

### 4.1 文件位置

```
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── fastlio_mid360_real.yaml
```

### 4.2 参数说明

```yaml
mapping:
    extrinsic_est_en:  false      # true: 开启在线标定，false: 使用固定外参
    extrinsic_T: [ -0.011, -0.02329, 0.04412 ]  # 平移向量 (x, y, z)，单位：米
    extrinsic_R: [1., 0., 0.,      # 旋转矩阵（3x3）
                  0., 1., 0.,
                  0., 0., 1.]
```

| 参数 | 说明 | 典型值 |
| --- | --- | --- |
| `extrinsic_est_en` | 是否在线估计外参 | 建图时 true，定位时 false |
| `extrinsic_T` | 雷达相对 IMU 的位置偏移 | 厘米级，取决于雷达和 IMU 的相对位置 |
| `extrinsic_R` | 雷达相对 IMU 的旋转矩阵 | 由安装角度决定 |

### 4.3 旋转矩阵说明

当前 R2 实车配置 `[1,0,0; 0,1,0; 0,0,1]` 表示使用固定雷达-IMU 旋转外参。

**常见旋转矩阵：**

| 安装方式 | extrinsic_R |
| --- | --- |
| 当前（R2 实车） | `[1,0,0; 0,1,0; 0,0,1]` |
| 水平朝上 | `[1,0,0; 0,-1,0; 0,0,-1]` |
| 水平朝下（倒装） | `[1,0,0; 0,1,0; 0,0,1]` |

---

## 五、Livox 驱动配置

### 5.1 文件位置

实物导航涉及两个 `MID360_config.json`：

```
26_R2_version/
└── src/
    └── rc_nav/
        ├── rc_driver/
        │   └── livox_ros_driver2/
        │       └── src/
        │           └── config/
        │               └── MID360_config.json          # 单独测试雷达点云使用
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── MID360_config.json              # bringup_real.launch.py 使用
```

### 5.2 配置文件内容

```json
"lidar_configs" : [
  {
    "ip" : "192.168.1.76",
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

### 5.3 参数说明

| 参数 | 说明 | 注意事项 |
| --- | --- | --- |
| `ip` | 雷达 IP 地址 | 必须与雷达机身码一致（机身码最后两位填到 IP 末尾） |
| `pcl_data_type` | 点云数据类型 | 通常为 1 |
| `pattern_mode` | 扫描模式 | 通常为 0 |
| `extrinsic_parameter` | 雷达外参 | 与 measurement_params_real.yaml 配合使用 |

### 5.4 雷达 IP 修改步骤

1. 查看雷达机身码（通常在雷达底部标签）
2. 假设机身码最后两位是 `76`
3. 修改两个 `MID360_config.json` 中的 `ip` 为 `192.168.1.76`
4. 确认工控机网口 IP 在同一网段（如 `192.168.1.100`）

---

## 六、激光扫描参数配置

### 6.1 文件位置

```
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── launch/
                └── bringup_real.launch.py
```

节点名称：`pointcloud_to_laserscan_node`

### 6.2 参数说明

```python
'angle_min': -3.14159,      # 扫描起始角（弧度），-π 即正后方
'angle_max': 3.14159,       # 扫描终止角（弧度），+π 即正后方
'angle_increment': 0.0043,  # 角度分辨率，约 0.25°
'scan_time': 0.3333,        # 扫描周期（秒）
'range_min': 0.45,          # 最小测距（米），避开雷达盲区
'range_max': 17.5,          # 最大测距（米）
'min_height': -1.0,         # 点云最低高度（米）
'max_height': 0.1,          # 点云最高高度（米）
'target_frame': 'livox_frame'  # 坐标系
```

### 6.3 常见问题与解决

| 问题 | 可能原因 | 解决方案 |
| --- | --- | --- |
| `/scan` 无数据 | 雷达未正常发布点云 | 检查雷达连接和 IP 配置 |
| 障碍物检测不到 | `range_max` 过小 | 增大 `range_max` |
| 地面被误识别为障碍 | `min_height` 过小 | 增大 `min_height` |
| 扫描范围不完整 | `angle_min/max` 范围过小 | 调整角度范围 |
| 雷达盲区干扰 | `range_min` 过小 | 增大 `range_min` |

---

## 七、修改后编译

### 7.1 单独编译雷达相关包

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select livox_ros_driver2 rc_nav_bringup
source install/setup.bash
```

### 7.2 完整编译

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 八、雷达选型对应参数

### 8.1 配置文件对应

| 雷达型号 | 配置文件 | 说明 |
| --- | --- | --- |
| Livox Mid360 | `fastlio_mid360_real.yaml` | 默认配置 |
| Livox Horizon | `horizon.yaml` | 需要单独配置 |
| Velodyne VLP-16 | `velodyne.yaml` | 需要单独配置 |
| Ouster OS1-64 | `ouster64.yaml` | 需要单独配置 |

### 8.2 lidar_type 说明

| lidar_type | 对应雷达 |
| --- | --- |
| 1 | Livox 系列（Mid360, Horizon） |
| 2 | Velodyne 系列 |
| 3 | Ouster 系列 |

---

## 九、完整配置检查清单

更换雷达或调整安装位置后，按以下清单检查：

- [ ] 修改 `measurement_params_real.yaml` 中的 xyz 和 rpy
- [ ] 修改 `r2_robot_real.xacro` 中对应的 xyz 和 rpy（保持一致）
- [ ] 修改两个 `MID360_config.json` 中的雷达 IP
- [ ] 检查 `fastlio_mid360_real.yaml` 中的 extrinsic_T 和 extrinsic_R
- [ ] 如有需要，调整 `pointcloud_to_laserscan_node` 的参数
- [ ] 重新编译：`colcon build --symlink-install`
- [ ] 启动雷达检查点云是否正常
- [ ] 启动导航检查建图/定位是否正常

---

## 十、快速参考

### 10.1 雷达高度修改

**文件位置：**

```
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── measurement_params_real.yaml
```

修改 `xyz` 中的 z 值：

```yaml
base_link2livox_frame:
  xyz: "0.11 0.3 0.52"  # z=0.52 表示高度 52cm
```

### 10.2 雷达角度修改

**文件位置：**

```
26_R2_version/
└── src/
    └── rc_nav/
        └── rc_nav_bringup/
            └── config/
                └── reality/
                    └── measurement_params_real.yaml
```

修改 `rpy` 值：

```yaml
base_link2livox_frame:
  rpy: "0.0 0.0 0.0"  # 当前 R2 实车安装角度
```

### 10.3 雷达 IP 修改

**文件位置：**

```
26_R2_version/
└── src/
    └── rc_nav/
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

修改两个文件中的 `ip`：

```json
"ip" : "192.168.1.76",  // 机身码 76 对应 192.168.1.76
```
