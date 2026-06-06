# rc_decision 说明与操作步骤

本文档说明 `rc_decision` 在当前 `26_R2_version` 中的作用、数据流、配置参数、
启动步骤和检查方法。

## 一、功能说明

`rc_decision` 负责根据 AprilTag 检测结果和 MCU 反馈状态，生成给下位机的爬台阶控制指令。

当前数据流如下：

```text
D435 相机
  -> AprilTag 检测
  -> /tag_detections
  -> rc_decision
  -> /data_ai
  -> rc_serial_driver
  -> MCU

MCU
  -> rc_serial_driver
  -> /data_mcu
  -> rc_decision
```

其中：

| 模块 | 作用 |
| --- | --- |
| `rc_tag_detection` | 从 D435 图像中识别 AprilTag，并发布 `/tag_detections` |
| `rc_decision` | 根据 Tag 距离和 MCU 状态执行爬台阶状态机 |
| `rc_serial_driver` | 在 ROS 消息和串口数据包之间转换 |
| MCU | 接收 `/data_ai` 对应的控制数据，并反馈 `/data_mcu` 状态 |

## 二、主要文件

```text
src/
└── rc_decision/
    ├── rc_decision/
    │   ├── node.py                  # ROS2 决策节点
    │   ├── step_climb_controller.py # 爬台阶状态机
    │   ├── tag_detection_node.py    # AprilTag 检测节点
    │   ├── apriltag_detector.py     # AprilTag 检测封装
    │   └── protocol.py              # Python 侧数据类说明
    ├── src/
    │   ├── rc_decision.py           # rc_decision 可执行入口
    │   └── rc_tag_detection.py      # rc_tag_detection 可执行入口
    ├── config/
    │   └── decision.yaml            # 决策参数
    └── launch/
        └── rc_decision.launch.py    # 启动文件
```

串口和消息相关文件：

```text
src/
├── rc_msgs/
│   └── msg/
│       ├── DataAI.msg
│       ├── DataMCU.msg
│       ├── TagDetection.msg
│       └── TagDetections.msg
└── rc_serial_driver/
    ├── include/
    │   └── rc_serial_driver/
    │       └── protocol.hpp
    └── src/
        └── rc_serial_driver.cpp
```

## 三、ROS 话题说明

`rc_decision` 订阅：

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/tag_detections` | `rc_msgs/msg/TagDetections` | AprilTag 检测结果 |
| `/data_mcu` | `rc_msgs/msg/DataMCU` | MCU 反馈状态 |

`rc_decision` 发布：

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/data_ai` | `rc_msgs/msg/DataAI` | 发给 MCU 的控制指令 |

当前 `rc_decision` 不订阅 `/nav_status`、不订阅 `/cmd_vel_move`，也不发布 `/nav_goal`。

## 四、消息字段说明

### 1. `/data_ai`

`/data_ai` 是上位机发给 MCU 的控制数据：

```text
float32 distance
float32 vx
float32 vy
```

字段含义：

| 字段 | 说明 |
| --- | --- |
| `distance` | 当前目标 Tag 距离 |
| `vx` | 前后方向速度指令 |
| `vy` | 横向速度指令，当前状态机默认输出 `0.0` |

### 2. `/data_mcu`

`/data_mcu` 是 MCU 发给上位机的反馈数据：

```text
uint8 front_state
uint8 behind_state
float32 vx
float32 vy
```

字段含义：

| 字段 | 说明 |
| --- | --- |
| `front_state` | 前机构状态，当前决策中 `1` 表示前机构动作完成 |
| `behind_state` | 后机构状态，当前决策中 `1` 表示后机构动作完成 |
| `vx` | MCU 反馈的实际前后速度 |
| `vy` | MCU 反馈的实际横向速度 |

### 3. `/tag_detections`

`/tag_detections` 是 AprilTag 检测结果：

```text
TagDetection:
  uint16 tag_id
  float32 distance
  float32 depth_real
  bool has_depth
  float32 roll
  float32 pitch
  float32 yaw
  float32 center_x
  float32 center_y

TagDetections:
  rc_msgs/TagDetection[] detections
```

`rc_decision` 会从检测列表中寻找 `target_tag_id` 对应的 Tag，并使用它的 `distance`
作为爬台阶距离判断依据。

## 五、参数说明

参数文件：

```text
src/
└── rc_decision/
    └── config/
        └── decision.yaml
```

当前参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `target_tag_id` | `0` | 目标 AprilTag ID |
| `dist_front_lift` | `0.50` | 到达该距离并停下后，等待前机构动作 |
| `dist_behind_lift` | `0.30` | 前机构完成后，到达该距离并停下，等待后机构动作 |
| `dist_final_stop` | `0.20` | 后机构完成后，到达该距离并停下，进入完成状态 |
| `approach_vx` | `0.30` | 接近台阶阶段速度 |
| `climb_vx` | `0.20` | 前机构完成后的爬升速度 |
| `final_vx` | `0.20` | 后机构完成后的最终前进速度 |
| `stop_speed_thresh` | `0.02` | 判断车体是否停止的速度阈值 |
| `stuck_timeout` | `3.0` | 判断卡住的超时时间 |
| `publish_rate_hz` | `20.0` | `/data_ai` 发布频率 |
| `data_ai_topic` | `/data_ai` | 控制输出话题 |
| `data_mcu_topic` | `/data_mcu` | MCU 反馈话题 |
| `tag_topic` | `/tag_detections` | Tag 检测输入话题 |

## 六、爬台阶流程

状态机文件：

```text
src/
└── rc_decision/
    └── rc_decision/
        └── step_climb_controller.py
```

当前状态流程：

```text
IDLE
  -> APPROACH_STEP
  -> FRONT_LIFT_WAIT
  -> FRONT_CLIMB
  -> BEHIND_LIFT_WAIT
  -> BEHIND_CLIMB
  -> DONE
```

执行逻辑：

1. `IDLE`：等待看到目标 Tag。
2. `APPROACH_STEP`：看到目标 Tag 后，以 `approach_vx` 接近台阶。
3. 当距离小于等于 `dist_front_lift` 且车体实际速度低于 `stop_speed_thresh`，进入 `FRONT_LIFT_WAIT`。
4. `FRONT_LIFT_WAIT`：等待 MCU 反馈 `front_state == 1`。
5. `FRONT_CLIMB`：以 `climb_vx` 继续前进。
6. 当距离小于等于 `dist_behind_lift` 且车体停止，进入 `BEHIND_LIFT_WAIT`。
7. `BEHIND_LIFT_WAIT`：等待 MCU 反馈 `behind_state == 1`。
8. `BEHIND_CLIMB`：以 `final_vx` 继续前进。
9. 当距离小于等于 `dist_final_stop` 且车体停止，进入 `DONE`。
10. `DONE`：输出零速度。

如果上一周期有速度指令，但 MCU 反馈实际速度持续低于 `stop_speed_thresh`
超过 `stuck_timeout`，状态机会判断为卡住，并把当前前进速度置为 `0.0`。

## 七、操作步骤

### 1. 编译

进入工作空间：

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
```

只编译决策包：

```bash
colcon build --symlink-install --packages-select rc_decision
source install/setup.bash
```

如果修改过消息或串口协议，编译相关包：

```bash
colcon build --symlink-install --packages-select rc_msgs rc_serial_driver rc_decision
source install/setup.bash
```

### 2. 启动 AprilTag 检测

单相机模式：

```bash
ros2 run rc_decision rc_tag_detection
```

双相机模式：

```bash
ros2 run rc_decision rc_tag_detection --dual
```

检查 Tag 检测结果：

```bash
ros2 topic echo /tag_detections
```

### 3. 启动串口驱动

使用默认串口配置启动：

```bash
ros2 launch rc_serial_driver rc_serial_driver.launch.py
```

检查 MCU 反馈：

```bash
ros2 topic echo /data_mcu
```

### 4. 启动决策节点

直接运行并加载参数：

```bash
ros2 run rc_decision rc_decision --ros-args \
  --params-file src/rc_decision/config/decision.yaml
```

检查决策输出：

```bash
ros2 topic echo /data_ai
```

### 5. 使用 launch 文件启动

当前启动文件路径：

```text
src/
└── rc_decision/
    └── launch/
        └── rc_decision.launch.py
```

启动命令：

```bash
ros2 launch rc_decision rc_decision.launch.py
```

注意：当前 launch 文件里写的是 `default.yaml`，但仓库中实际配置文件是
`decision.yaml`：

```text
src/
└── rc_decision/
    ├── config/
    │   └── decision.yaml
    └── launch/
        └── rc_decision.launch.py  # 当前引用 default.yaml
```

如果直接用 launch 启动，需要先把 launch 文件中的 `default.yaml` 改成
`decision.yaml`，或者补充对应的 `default.yaml` 文件。

另外，当前 launch 文件声明了 `dual_camera` 参数，但这个参数没有参与条件判断。
launch 文件启动的是两个单相机 `rc_tag_detection` 进程，并不会自动进入
`rc_tag_detection --dual` 分支。

## 八、运行检查

启动后建议依次检查：

```bash
ros2 topic list
ros2 topic info /tag_detections
ros2 topic info /data_mcu
ros2 topic info /data_ai
```

查看具体数据：

```bash
ros2 topic echo /tag_detections
ros2 topic echo /data_mcu
ros2 topic echo /data_ai
```

正常情况下：

1. 相机看到目标 Tag 后，`/tag_detections` 中应出现对应的 `tag_id` 和 `distance`。
2. MCU 正常通信时，`/data_mcu` 应持续输出 `front_state`、`behind_state`、`vx`、`vy`。
3. 决策节点运行后，`/data_ai` 应按 `publish_rate_hz` 输出 `distance`、`vx`、`vy`。

## 九、调参步骤

### 1. 修改目标 Tag

编辑：

```text
src/
└── rc_decision/
    └── config/
        └── decision.yaml
```

修改：

```yaml
target_tag_id: 0
```

改成实际台阶目标 Tag 的 ID。

### 2. 修改停车距离

根据实际场地调整：

```yaml
dist_front_lift: 0.50
dist_behind_lift: 0.30
dist_final_stop: 0.20
```

距离单位是米。数值越大，动作触发越早；数值越小，车会更靠近 Tag 后再触发。

### 3. 修改速度

根据底盘运动效果调整：

```yaml
approach_vx: 0.30
climb_vx: 0.20
final_vx: 0.20
```

如果车体冲击过大，降低对应速度；如果动作太慢，可以小幅提高。

### 4. 修改停止和卡住判断

```yaml
stop_speed_thresh: 0.02
stuck_timeout: 3.0
```

如果车体已经停下但状态机不进入等待状态，可以适当增大 `stop_speed_thresh`。
如果误判卡住，可以适当增大 `stuck_timeout`。

修改参数后重新启动 `rc_decision` 即可；只改 YAML 不需要重新编译。

## 十、串口协议对齐

当前串口结构体在：

```text
src/
└── rc_serial_driver/
    └── include/
        └── rc_serial_driver/
            └── protocol.hpp
```

协议 ID：

```cpp
#define ID_MCU (0xC4)
#define ID_AI  (0xB5)
```

MCU 发给上位机：

```cpp
typedef struct __attribute__((packed))
{
  uint8_t front_state;
  uint8_t behind_state;
  float Vx;
  float Vy;
} DataMCU_t;
```

上位机发给 MCU：

```cpp
typedef struct __attribute__((packed))
{
  float distance;
  float Vx;
  float Vy;
} DataAI_t;
```

下位机结构体需要和这里保持完全一致，包括字段顺序、字段类型和字节长度。

CRC 当前使用 `CRC16-CCITT`，初始值 `0xFFFF`。计算范围从 `data` 字段开始，
不包含包头 `id`，也不包含末尾 `crc16`。

发送 `/data_ai` 时，字段写入位置在：

```text
src/
└── rc_serial_driver/
    └── src/
        └── rc_serial_driver.cpp
```

对应代码：

```cpp
package.data.distance = msg->distance;
package.data.Vx = msg->vx;
package.data.Vy = msg->vy;
```

解析 `/data_mcu` 时，对应代码：

```cpp
msg.front_state = mcu.data.front_state;
msg.behind_state = mcu.data.behind_state;
msg.vx = mcu.data.Vx;
msg.vy = mcu.data.Vy;
```

如果串口字段发生变化，需要同步检查：

```text
src/
├── rc_serial_driver/
│   ├── include/
│   │   └── rc_serial_driver/
│   │       └── protocol.hpp
│   └── src/
│       └── rc_serial_driver.cpp
└── rc_msgs/
    └── msg/
        ├── DataAI.msg
        └── DataMCU.msg
```

同时检查 MCU 端结构体、包长和 CRC 计算范围。

## 十一、常见问题

### 1. `/tag_detections` 没有数据

检查相机是否正常打开，AprilTag 是否在画面内，Tag 尺寸和相机参数是否正确。

### 2. `/data_mcu` 没有数据

检查串口设备名、波特率、下位机是否正在发送数据，以及包头是否为 `0xC4`。

### 3. `/data_ai` 没有数据

检查 `rc_decision` 是否启动，参数文件是否加载成功，`/tag_detections` 和
`/data_mcu` 是否正常。

### 4. 修改 `.msg` 后看不到新字段

重新编译相关包并重新 source：

```bash
colcon build --symlink-install --packages-select rc_msgs rc_serial_driver rc_decision
source install/setup.bash
```
