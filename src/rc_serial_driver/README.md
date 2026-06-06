# RC Serial Driver

ROS 2 serial driver for MCU communication.

## Build

```bash
cd ~/桌面/26_R2_version
source /opt/ros/humble/setup.bash
colcon build --packages-select rc_msgs rc_serial_driver
source install/setup.bash
```

## Run

```bash
ros2 launch rc_serial_driver rc_serial_driver.launch.py
```

Or run the executable directly:

```bash
ros2 run rc_serial_driver rc_serial_driver --ros-args \
  --params-file src/rc_serial_driver/config/serial_driver.yaml
```

## Topics

- publish: `/data_mcu`
- publish: `/data_pc`
- publish: `/data_pc_step`
- subscribe: `/data_ai`
- subscribe: `/step_cmd`
- subscribe: `/cmd_vel_move`

## Parameters

- `device_name`
- `baud_rate`
- `reconnect_interval_ms`
- `enable_statistics`
- `data_mcu_topic`
- `data_pc_topic`
- `data_pc_step_topic`
- `data_ai_topic`
- `step_cmd_topic`
- `step_cmd_repeat_period_ms`
- `step_cmd_repeat_timeout_ms`
- `cmd_vel_topic`

## Notes

- The package now uses its own POSIX serial backend and no longer depends on the external `serial` C++ package.
- Protocol definitions live in `include/rc_serial_driver/protocol.hpp`.
- Source files live in `src/`.

## Protocol

PC -> MCU commands:

```text
0x01 PC_CMD_HEARTBEAT
0x10 PC_CMD_CHASSIS
0x11 PC_CMD_POLE
0x12 PC_CMD_STEP
0x13 PC_CMD_ARM_SIMPLE
0x14 PC_CMD_ROD_NEW
0x15 PC_CMD_ORE_STORE
0x16 PC_CMD_AUTO_ACTION
0x20 PC_CMD_IMU
```

MCU -> PC feedback:

```text
0x81 PC_FEEDBACK_HEARTBEAT
0x90 PC_FEEDBACK_CHASSIS
0x91 PC_FEEDBACK_POLE
0x92 PC_FEEDBACK_STEP
0x93 PC_FEEDBACK_ARM_SIMPLE
0x94 PC_FEEDBACK_ROD_NEW
0x95 PC_FEEDBACK_ORE_STORE
0x96 PC_FEEDBACK_AUTO_ACTION
0x97 PC_FEEDBACK_IR_ORE
0xA0 PC_FEEDBACK_STATUS
```
