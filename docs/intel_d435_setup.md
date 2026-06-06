# Intel RealSense D435 与 AprilTag

本文档说明 D435 相机和 AprilTag 检测的使用方法，支持单相机和双相机两种模式。

## 硬件和系统

- Intel RealSense D435 / D435i × 1 或 × 2（双相机需要两个 USB 3.0 接口）。
- USB 3.0 接口（每个相机独立一个 USB 3.0 端口）。
- Ubuntu 22.04 + ROS 2 Humble。
- Python 3。

## 安装 RealSense SDK

推荐先用 apt：

```bash
sudo mkdir -p /etc/apt/keyrings
curl -sSf https://librealsense.intel.com/Debian/librealsense.pgp | \
  sudo tee /etc/apt/keyrings/librealsense.pgp > /dev/null

echo "deb [signed-by=/etc/apt/keyrings/librealsense.pgp] https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" | \
  sudo tee /etc/apt/sources.list.d/librealsense.list

sudo apt update
sudo apt install librealsense2-dkms librealsense2-utils
```

验证：

```bash
realsense-viewer
```

## Python 依赖

```bash
python3 -m pip install pyrealsense2 numpy opencv-python pupil-apriltags
```

如果 `pupil-apriltags` 装不上，可以尝试：

```bash
python3 -m pip install apriltag
```

或：

```bash
python3 -m pip install opencv-contrib-python
```

检测代码会优先使用可用后端。

## 权限

如果普通用户打不开相机，刷新 udev 规则：

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

然后重新插拔相机。

## 构建

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  rc_camera_driver \
  rc_decision \
  rc_msgs
source install/setup.bash
```

## 查看已连接相机

连接相机后，可用以下命令确认设备序列号：

```bash
python3 -c "from rc_camera_driver.intel_camera import list_devices; print(list_devices())"
```

输出类似：
```python
[{'serial': '_636102070566', 'name': 'Intel RealSense D435', 'firmware': '...', 'product_id': '...'}]
```

双相机时会列出两个设备。

## 运行 AprilTag 检测

### 单相机模式

```bash
ros2 run rc_decision rc_tag_detection
```

常用参数：

```bash
ros2 run rc_decision rc_tag_detection --ros-args \
  -p show_gui:=true \
  -p tag_size:=0.165
```

使用外部标定：

```bash
ros2 run rc_decision rc_tag_detection --ros-args \
  -p calib_dir:=src/data/output
```

关闭深度：

```bash
ros2 run rc_decision rc_tag_detection --ros-args \
  -p enable_depth:=false
```

调分辨率和帧率：

```bash
ros2 run rc_decision rc_tag_detection --ros-args \
  -p width:=640 \
  -p height:=480 \
  -p fps:=60
```

### 双相机模式

使用 `--dual` 参数启动双相机检测（需要连接两个 D435）：

```bash
ros2 run rc_decision rc_tag_detection --dual
```

指定相机序列号（可选，用于固定前后对应关系）：

```bash
ros2 run rc_decision rc_tag_detection --dual --ros-args \
  -p front_serial:=_636102070566 \
  -p rear_serial:=_636102070567
```

分别设置前后相机标定文件：

```bash
ros2 run rc_decision rc_tag_detection --dual --ros-args \
  -p front_calib_dir:=src/data/output_front \
  -p rear_calib_dir:=src/data/output_rear
```

双相机模式参数说明：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `front_serial` | 自动 | 前相机序列号 |
| `rear_serial` | 自动 | 后相机序列号 |
| `front_calib_dir` | "" | 前相机标定文件目录 |
| `rear_calib_dir` | "" | 后相机标定文件目录 |
| `front_window_name` | front_camera | 前相机 GUI 窗口名 |
| `rear_window_name` | rear_camera | 后相机 GUI 窗口名 |
| `front_topic` | /tag_detections_front | 前相机检测话题 |
| `rear_topic` | /tag_detections_rear | 后相机检测话题 |

## 话题

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/tag_detections` | `rc_msgs/msg/TagDetections` | 合并后的 Tag 检测结果（双相机时为前后合并） |
| `/tag_detections_front` | `rc_msgs/msg/TagDetections` | 前相机 Tag 检测结果（仅双相机模式） |
| `/tag_detections_rear` | `rc_msgs/msg/TagDetections` | 后相机 Tag 检测结果（仅双相机模式） |
| `/data_mcu` | `rc_msgs/msg/DataMCU` | MCU 状态输入 |
| `/data_ai` | `rc_msgs/msg/DataAI` | 决策输出 |

## 运行决策节点

```bash
ros2 launch rc_decision rc_decision.launch.py
```

这个 launch 只启动决策节点，不会自动启动相机检测节点。需要视觉检测时，另开终端运行 `rc_tag_detection`（单相机或双相机）。

## 常见问题

| 现象 | 检查 |
| --- | --- |
| 找不到 RealSense | USB 线是否是 3.0，`realsense-viewer` 是否能打开 |
| `pyrealsense2` 导入失败 | Python 环境是否和当前终端一致 |
| 画面太暗 | 降低 `exposure` 参数或使用自动曝光 |
| 检测距离不准 | `tag_size` 是否和实际 Tag 边长一致 |
| 没有 `/tag_detections` | `rc_tag_detection` 是否正在运行 |
