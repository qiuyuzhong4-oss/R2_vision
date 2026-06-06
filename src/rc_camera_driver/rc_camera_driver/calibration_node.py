#!/usr/bin/env python3
"""
calibration_node.py — 副进程: 相机位姿标定 & TF发布 (v2 — 云台+吸盘杆结构)

职责:
  1. 订阅 /data_mcu (来自串口驱动的MCU数据), 获取云台角度+杆电机角度+吸盘舵机角度
  2. 发布静态TF: base_link→gimbal_base, base_link→rod_base,
                  suction_servo→camera2, suction_servo→suction_cup
  3. 发布动态TF: gimbal_base→camera1, rod_base→rod, rod→suction_servo
  4. 以100Hz频率持续广播TF变换

TF树 (v2 云台+吸盘杆结构):
  base_link (导航系统已有)
    ├── gimbal_base  ← 静态 (固定偏移)
    │     └── camera1 ← 动态 (云台yaw/pitch + 手眼标定)
    └── rod_base     ← 静态 (固定偏移, 杆电机安装位)
          └── rod            ← 动态 (杆电机角度)
                └── suction_servo ← 动态 (吸盘舵机角度)
                      ├── camera2     ← 静态 (相机固定在舵机输出端)
                      └── suction_cup ← 静态 (吸盘相对舵机输出端偏移)

数据流:
  MCU → /dev/ttyUSB0 → rc_serial_driver → /data_mcu → 本节点 → TF广播

依赖:
  - 导航系统已启动 (提供 map→odom→base_link 的TF)
  - rc_serial_driver 已启动 (提供 /data_mcu 话题)
"""

import os
import yaml
import math
import numpy as np

import rclpy
from rclpy.node import Node
from rc_msgs.msg import DataMCU
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


PC_FEEDBACK_ARM_SIMPLE = 0x93  # 吸盘舵机 (joint1) + 杆电机 (joint2) 反馈, 单位 rad
# 注: 0x94 ROD_NEW 和云台反馈电控尚未实现, 暂不解析


def load_yaml(filename):
    """加载YAML配置文件 (从包 share 目录)"""
    from ament_index_python.packages import get_package_share_directory
    config_dir = os.path.join(get_package_share_directory('rc_camera_driver'), 'config')
    path = os.path.join(config_dir, filename)
    with open(path, 'r') as f:
        return yaml.safe_load(f)


class CalibrationNode(Node):
    """副进程节点: 相机位姿广播 (v2 云台+吸盘杆)"""

    def __init__(self):
        super().__init__('calibration_node')

        # ======== 加载配置 ========
        robot_cfg = load_yaml('robot_params.yaml')
        handeye_cfg = load_yaml('hand_eye_params.yaml')

        self.robot = robot_cfg['robot']
        self.frames = robot_cfg['frames']
        self.cam1_cfg = handeye_cfg['camera1']
        self.cam2_cfg = handeye_cfg['camera2']

        # 提取结构参数
        self.base_to_gimbal = self.robot['base_to_gimbal']
        self.base_to_rod_base = self.robot['base_to_rod_base']
        self.rod_length = self.robot['rod_length']
        self.rod_dir_zero = self.robot['rod_direction_zero']
        self.rod_motor_axis = self.robot.get('rod_motor_axis', 'y')
        self.suc_servo_axis = self.robot.get('suc_servo_axis', 'y')
        self.suction_servo_to_cup = self.robot.get(
            'suction_servo_to_cup',
            {'x': 0.0, 'y': 0.0, 'z': -0.05})

        # ======== TF广播器 ========
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.dynamic_broadcaster = TransformBroadcaster(self)

        # 先发布静态变换
        self._publish_static_transforms()

        # ======== 订阅MCU数据 (通过串口驱动桥接) ========
        # DataMCU.msg 待电控添加的字段:
        #   gimbal_yaw_deg / gimbal_pitch_deg → 云台角度
        #   rod_motor_deg → 杆电机角度
        #   suc_servo_deg → 吸盘舵机角度
        mcu_topic = robot_cfg.get('mcu_topic', '/data_mcu')
        self.mcu_sub = self.create_subscription(
            DataMCU, mcu_topic, self._mcu_callback, 10)

        # ======== 动态TF定时发布 (100Hz) ========
        self.dynamic_timer = self.create_timer(0.01, self._publish_dynamic_transforms)

        # 缓存最新的MCU角度数据 (默认0 = 零位, 单位 rad)
        self.latest_gimbal_yaw = 0.0     # 云台偏航 (rad) — 待电控写云台反馈
        self.latest_gimbal_pitch = 0.0   # 云台俯仰 (rad) — 待电控写云台反馈
        self.latest_rod_motor = 0.0      # 杆电机角度 (rad)
        self.latest_suc_servo = 0.0      # 吸盘舵机角度 (rad)

        # 记录数据时间戳，用于检测数据同步问题
        self._gimbal_timestamp = None
        self._rod_timestamp = None
        self._sync_timeout_sec = 0.5  # 数据过期阈值

        self.get_logger().info('标定节点已启动 (v2 云台+吸盘杆结构)')
        self.get_logger().info(f'  订阅话题: {mcu_topic}')
        self.get_logger().info(
            '  TF静态: base_link→gimbal_base, base_link→rod_base, '
            'suction_servo→camera2, suction_servo→suction_cup')
        self.get_logger().info(
            '  TF动态: gimbal_base→camera1, rod_base→rod, rod→suction_servo @100Hz')

    # ==================== 静态TF发布 ====================

    def _publish_static_transforms(self):
        """发布不随时间变化的固定变换 (仅启动时发布一次)"""
        from scipy.spatial.transform import Rotation as R

        transforms = []

        # base_link → gimbal_base (云台基座固定偏移)
        t_gimbal = self._build_transform_msg(
            parent=self.frames['base'],
            child=self.frames['gimbal_base'],
            t_xyz=self.base_to_gimbal,
            rpy_deg={'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0})
        transforms.append(t_gimbal)

        # base_link → rod_base (杆基座固定偏移)
        t_rod_base = self._build_transform_msg(
            parent=self.frames['base'],
            child=self.frames['rod_base'],
            t_xyz=self.base_to_rod_base,
            rpy_deg={'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0})
        transforms.append(t_rod_base)

        # suction_servo → camera2
        # 相机固定在吸盘舵机输出端，因此跟随 suc_servo_deg 一起转。
        t_cam2 = self._build_transform_msg(
            parent=self.frames['suction_servo'],
            child=self.frames['camera2'],
            t_xyz=self.cam2_cfg['translation'],
            rpy_deg=self.cam2_cfg['rotation_rpy_deg'])
        transforms.append(t_cam2)

        # suction_servo → suction_cup (吸盘相对舵机输出端的固定偏移)
        t_suc = self._build_transform_msg(
            parent=self.frames['suction_servo'],
            child=self.frames['suction_cup'],
            t_xyz=self.suction_servo_to_cup,
            rpy_deg={'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0})
        transforms.append(t_suc)

        self.static_broadcaster.sendTransform(transforms)
        self.get_logger().info('静态TF已发布 (v2)')

    # ==================== 动态TF发布 ====================

    def _mcu_callback(self, msg: DataMCU):
        """
        MCU数据回调: 缓存云台角度和杆/舵机角度

        DataMCU.msg 机械角度字段 (单位 rad, 与 PC_ArmSimpleFeedback_t 一致):
          arm_simple_joint1_angle_rad → 吸盘舵机角度 (joint1_angle_rad)
          arm_simple_joint2_angle_rad → 杆电机角度 (joint2_angle_rad)
        注: 26_R2_version 的 DataMCU.msg 中这两个字段是 arm_simple_* 命名
            (与版本_01 中的 suc_servo_rad/rod_motor_rad 语义等价)。
        注: 云台反馈电控侧尚未实现, latest_gimbal_* 暂保持 0.0。
        """
        feedback_cmd = int(msg.feedback_cmd)
        now = self.get_clock().now().nanoseconds * 1e-9  # 秒
        if feedback_cmd == PC_FEEDBACK_ARM_SIMPLE:
            # 26_R2_version 中 DataMCU.msg 没有 suc_servo_rad / rod_motor_rad,
            # 改用现有的 arm_simple_joint1_angle_rad / arm_simple_joint2_angle_rad
            # (语义对应: joint1=吸盘舵机, joint2=杆电机)
            self.latest_suc_servo = float(msg.arm_simple_joint1_angle_rad)
            self.latest_rod_motor = float(msg.arm_simple_joint2_angle_rad)
            self._rod_timestamp = now

    def _publish_dynamic_transforms(self):
        """
        定时器回调: 根据MCU角度数据计算并发布动态TF (100Hz)

        发布:
          gimbal_base → camera1 (云台yaw/pitch + 手眼标定)
          rod_base → rod (杆电机角度 + 杆长)
          rod → suction_servo (吸盘舵机角度)
        """
        now = self.get_clock().now().to_msg()

        transforms = []

        # --- gimbal_base → camera1 (云台角度 + 手眼标定) ---
        T_gimbal_cam1 = self._compute_gimbal_to_camera1(
            self.latest_gimbal_yaw, self.latest_gimbal_pitch)
        t_cam1 = self._matrix_to_transform_msg(
            T_gimbal_cam1,
            self.frames['gimbal_base'],
            self.frames['camera1'])
        t_cam1.header.stamp = now
        transforms.append(t_cam1)

        # --- rod_base → rod (电机角度 + 杆长) ---
        T_rod_base_rod = self._compute_rod_pose(self.latest_rod_motor)
        t_rod = self._matrix_to_transform_msg(
            T_rod_base_rod,
            self.frames['rod_base'],
            'rod')
        t_rod.header.stamp = now
        transforms.append(t_rod)

        # --- rod → suction_servo (舵机角度) ---
        T_rod_servo = self._compute_suction_servo_pose(self.latest_suc_servo)
        t_servo = self._matrix_to_transform_msg(
            T_rod_servo,
            'rod',
            self.frames['suction_servo'])
        t_servo.header.stamp = now
        transforms.append(t_servo)

        self.dynamic_broadcaster.sendTransform(transforms)

    # ==================== 正运动学计算 ====================

    def _compute_gimbal_to_camera1(self, yaw_rad, pitch_rad):
        """
        计算 camera1 在 gimbal_base 下的位姿

        运动链: gimbal_base → yaw(Z轴) → pitch(Y轴) → camera1(手眼标定)

        Args:
            yaw_rad: 云台偏航角 (rad)
            pitch_rad: 云台俯仰角 (rad)

        Returns:
            T: 4x4 numpy 变换矩阵 (gimbal_base → camera1)
        """
        from scipy.spatial.transform import Rotation as R

        T = np.eye(4)

        # Step 1: 云台偏航 (绕Z轴) + Step 2: 云台俯仰 (绕Y轴)
        # 运动链: gimbal_base → yaw(Z) → pitch(Y) → camera1
        # 先yaw后pitch: R_total = R_pitch @ R_yaw (左乘后变换)
        R_yaw = R.from_euler('z', yaw_rad, degrees=False).as_matrix()
        R_pitch = R.from_euler('y', pitch_rad, degrees=False).as_matrix()
        T[:3, :3] = R_pitch @ R_yaw

        # Step 3: 手眼标定偏移 (云台旋转中心 → 相机光心)
        T[0, 3] = self.cam1_cfg['translation']['x']
        T[1, 3] = self.cam1_cfg['translation']['y']
        T[2, 3] = self.cam1_cfg['translation']['z']

        # Step 4: 手眼标定旋转
        rpy = self.cam1_cfg['rotation_rpy_deg']
        R_handeye = R.from_euler('xyz',
            [rpy['roll'], rpy['pitch'], rpy['yaw']], degrees=True).as_matrix()
        T[:3, :3] = T[:3, :3] @ R_handeye

        return T

    def _compute_rod_pose(self, motor_rad):
        """
        计算 rod 帧在 rod_base 下的位姿

        运动链: rod_base → 电机旋转(Y轴) → 沿杆方向平移(rod_length)

        Args:
            motor_rad: 杆电机角度 (rad), 控制杆的俯仰

        Returns:
            T: 4x4 numpy 变换矩阵 (rod_base → rod)
        """
        from scipy.spatial.transform import Rotation as R

        T = np.eye(4)

        # Step 1: 电机旋转 (绕Y轴俯仰)
        R_motor = R.from_euler(self.rod_motor_axis, motor_rad, degrees=False).as_matrix()
        T[:3, :3] = R_motor

        # Step 2: 沿旋转后的杆方向平移 rod_length
        # 零位时杆沿 +X, 旋转后需将方向向量也旋转
        rod_dir = np.array([self.rod_dir_zero['x'],
                            self.rod_dir_zero['y'],
                            self.rod_dir_zero['z']])
        rod_dir_rotated = R_motor @ rod_dir
        T[0, 3] = rod_dir_rotated[0] * self.rod_length
        T[1, 3] = rod_dir_rotated[1] * self.rod_length
        T[2, 3] = rod_dir_rotated[2] * self.rod_length

        return T

    def _compute_suction_servo_pose(self, servo_rad):
        """
        计算 suction_servo 在 rod 下的位姿

        运动链: rod → 舵机旋转 → suction_servo。
        camera2 和 suction_cup 都是 suction_servo 的子坐标系，所以都会跟随舵机转动。

        Args:
            servo_rad: 吸盘舵机角度 (rad)

        Returns:
            T: 4x4 numpy 变换矩阵 (rod → suction_servo)
        """
        from scipy.spatial.transform import Rotation as R

        T = np.eye(4)

        # 舵机旋转。舵机轴方向由 robot_params.yaml 的 suc_servo_axis 指定。
        R_servo = R.from_euler(self.suc_servo_axis, servo_rad, degrees=False).as_matrix()
        T[:3, :3] = R_servo

        return T

    # ==================== 辅助方法 ====================

    def _build_transform_msg(self, parent, child, t_xyz, rpy_deg):
        """从平移+RPY构建 TransformStamped 消息"""
        from scipy.spatial.transform import Rotation as R

        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.transform.translation.x = float(t_xyz['x'])
        msg.transform.translation.y = float(t_xyz['y'])
        msg.transform.translation.z = float(t_xyz['z'])

        quat = R.from_euler('xyz',
            [rpy_deg['roll'], rpy_deg['pitch'], rpy_deg['yaw']],
            degrees=True).as_quat()  # [x, y, z, w]

        msg.transform.rotation.x = quat[0]
        msg.transform.rotation.y = quat[1]
        msg.transform.rotation.z = quat[2]
        msg.transform.rotation.w = quat[3]
        return msg

    def _matrix_to_transform_msg(self, matrix, parent, child):
        """将4x4变换矩阵转为 TransformStamped 消息"""
        from scipy.spatial.transform import Rotation as R

        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.transform.translation.x = float(matrix[0, 3])
        msg.transform.translation.y = float(matrix[1, 3])
        msg.transform.translation.z = float(matrix[2, 3])

        quat = R.from_matrix(matrix[:3, :3]).as_quat()
        msg.transform.rotation.x = quat[0]
        msg.transform.rotation.y = quat[1]
        msg.transform.rotation.z = quat[2]
        msg.transform.rotation.w = quat[3]
        return msg


def main():
    rclpy.init()
    node = CalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
