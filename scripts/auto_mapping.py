#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from gazebo_msgs.srv import GetEntityState
from rclpy.node import Node


# Gazebo/world 坐标系航点。每一段都是直线平移，车头不转向。
WAYPOINT_MODES = {
    # 默认模式保持旧脚本路线不变。
    '3d': [
        (0.5, 11.0),
        (5.5, 11.0),
        (5.5, 3.2),
        (0.5, 3.2),
        (0.5, 0.6),
        (4.5, 0.5),
    ],
    '2d': [
        (0.5, 11.0),
        (5.5, 11.0),
        (5.5, 3.2),
        (0.5, 3.2),
        (0.5, 6.94),
        (0.5, 0.6),
        (4.5, 0.5),
    ],
}

DEFAULT_WAYPOINT_MODE = '3d'
WORLD_WAYPOINTS = WAYPOINT_MODES[DEFAULT_WAYPOINT_MODE]


def normalize_waypoint_mode(mode):
    normalized = str(mode).strip().lower()
    if normalized not in WAYPOINT_MODES:
        valid = ', '.join(sorted(WAYPOINT_MODES))
        raise ValueError(f'未知自动巡航模式：{mode}，可选：{valid}')
    return normalized


def parse_cli_args(argv):
    parser = argparse.ArgumentParser(
        description='按 Gazebo world 坐标自动巡航，用于 RC_2026 自动建图'
    )
    parser.add_argument(
        'mode_positional',
        nargs='?',
        help='自动巡航模式；默认 3d，保持旧路线不变',
    )
    parser.add_argument(
        '--mode',
        dest='mode',
        help='自动巡航模式；3d 为旧路线，2d 为平面建图路线',
    )
    args, ros_args = parser.parse_known_args(argv[1:])
    mode = args.mode or args.mode_positional or DEFAULT_WAYPOINT_MODE
    try:
        mode = normalize_waypoint_mode(mode)
    except ValueError as exc:
        parser.error(str(exc))
    return mode, [argv[0], *ros_args]

class AutoMapping(Node):
    def __init__(self, waypoint_mode=DEFAULT_WAYPOINT_MODE):
        super().__init__('auto_mapping')

        self.declare_parameter('entity_name', 'R2')
        self.declare_parameter('max_speed', 0.60)
        self.declare_parameter('min_speed', 0.04)
        self.declare_parameter('tolerance', 0.05)
        self.declare_parameter('control_rate', 25.0)
        self.declare_parameter('brake_gain', 0.65)
        self.declare_parameter('cross_track_gain', 0.6)
        self.declare_parameter('max_cross_speed', 0.08)
        self.declare_parameter('stop_hold_sec', 1.2)
        self.declare_parameter('cmd_vel_world_frame', False)

        self.entity_name = self.get_parameter('entity_name').value
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.tolerance = float(self.get_parameter('tolerance').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.brake_gain = float(self.get_parameter('brake_gain').value)
        self.cross_track_gain = float(self.get_parameter('cross_track_gain').value)
        self.max_cross_speed = float(self.get_parameter('max_cross_speed').value)
        self.stop_hold_sec = float(self.get_parameter('stop_hold_sec').value)
        self.cmd_vel_world_frame = bool(self.get_parameter('cmd_vel_world_frame').value)
        self.waypoint_mode = normalize_waypoint_mode(waypoint_mode)
        self.waypoints = WAYPOINT_MODES[self.waypoint_mode]

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_client = self.create_client(GetEntityState, '/gazebo/get_entity_state')

        self.get_logger().info(
            f'AutoMapping 启动：mode={self.waypoint_mode}，直接按 Gazebo world 坐标发布 /cmd_vel，'
            f'车头保持不转向，航点数={len(self.waypoints)}'
        )
        self.wait_for_gazebo_state()
        self.run_waypoints()

    def wait_for_gazebo_state(self):
        start_time = time.time()
        while rclpy.ok() and not self.state_client.wait_for_service(timeout_sec=1.0):
            elapsed = int(time.time() - start_time)
            self.get_logger().info(f'等待 /gazebo/get_entity_state 服务（已等待 {elapsed}s）...')
            if elapsed > 60:
                raise RuntimeError('等待 /gazebo/get_entity_state 超时，请确认 world 中已加载 libgazebo_ros_state.so')

        start_time = time.time()
        while rclpy.ok():
            state = self.get_world_state()
            if state is not None:
                x, y, yaw = state
                self.get_logger().info(
                    f'Gazebo 状态就绪：{self.entity_name} world=({x:.2f}, {y:.2f}), yaw={yaw:.2f}'
                )
                return
            elapsed = int(time.time() - start_time)
            self.get_logger().info(f'等待实体 {self.entity_name} 出现（已等待 {elapsed}s）...')
            if elapsed > 60:
                raise RuntimeError(f'找不到 Gazebo 实体 {self.entity_name}')
            time.sleep(1.0)

    def get_world_state(self):
        request = GetEntityState.Request()
        request.name = self.entity_name
        request.reference_frame = 'world'

        future = self.state_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=0.25)
        if not future.done() or future.result() is None:
            return None

        response = future.result()
        if not response.success:
            return None

        pose = response.state.pose
        return pose.position.x, pose.position.y, self.yaw_from_quaternion(pose.orientation)

    @staticmethod
    def yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def clamp(value, lower, upper):
        return max(lower, min(upper, value))

    @staticmethod
    def sign(value):
        return 1.0 if value >= 0.0 else -1.0

    def publish_world_velocity(self, vx_world, vy_world, yaw):
        msg = Twist()

        if self.cmd_vel_world_frame:
            msg.linear.x = vx_world
            msg.linear.y = vy_world
        else:
            cos_yaw = math.cos(yaw)
            sin_yaw = math.sin(yaw)
            msg.linear.x = cos_yaw * vx_world + sin_yaw * vy_world
            msg.linear.y = -sin_yaw * vx_world + cos_yaw * vy_world

        msg.angular.z = 0.0
        self.cmd_vel_pub.publish(msg)

    def publish_stop(self, duration_sec=None):
        if duration_sec is None:
            duration_sec = self.stop_hold_sec

        stop_msg = Twist()
        deadline = time.time() + duration_sec
        while rclpy.ok() and time.time() < deadline:
            self.cmd_vel_pub.publish(stop_msg)
            time.sleep(0.04)

    def drive_to_waypoint(self, index, target_x, target_y):
        start_state = self.get_world_state()
        if start_state is None:
            raise RuntimeError('无法读取起步位置')

        start_x, start_y, _ = start_state
        dx = target_x - start_x
        dy = target_y - start_y
        axis = 'x' if abs(dx) >= abs(dy) else 'y'
        direction = self.sign(dx if axis == 'x' else dy)
        target_axis = target_x if axis == 'x' else target_y
        target_cross = target_y if axis == 'x' else target_x

        self.get_logger().info(
            f'[{index}/{len(self.waypoints)}] 直线平移到 ({target_x:.2f}, {target_y:.2f})，'
            f'主轴={axis}, 起点=({start_x:.2f}, {start_y:.2f})'
        )

        dt = 1.0 / max(self.control_rate, 1.0)
        miss_count = 0
        last_log_time = 0.0

        while rclpy.ok():
            state = self.get_world_state()
            if state is None:
                miss_count += 1
                self.publish_stop(0.08)
                if miss_count > 20:
                    raise RuntimeError('连续无法读取 Gazebo 位置，已停车')
                continue
            miss_count = 0

            current_x, current_y, yaw = state
            current_axis = current_x if axis == 'x' else current_y
            current_cross = current_y if axis == 'x' else current_x
            remaining = direction * (target_axis - current_axis)

            if remaining <= self.tolerance:
                self.publish_stop()
                error_x = target_x - current_x
                error_y = target_y - current_y
                self.get_logger().info(
                    f'航点到达/目标线前停车：({target_x:.2f}, {target_y:.2f})，'
                    f'当前=({current_x:.2f}, {current_y:.2f})，误差=({error_x:.3f}, {error_y:.3f})'
                )
                return

            forward_speed = min(self.max_speed, self.brake_gain * remaining)
            forward_speed = max(self.min_speed, forward_speed)
            cross_error = target_cross - current_cross
            cross_speed = self.clamp(
                self.cross_track_gain * cross_error,
                -self.max_cross_speed,
                self.max_cross_speed,
            )

            if axis == 'x':
                vx_world = direction * forward_speed
                vy_world = cross_speed
            else:
                vx_world = cross_speed
                vy_world = direction * forward_speed

            self.publish_world_velocity(vx_world, vy_world, yaw)

            now = time.time()
            if now - last_log_time > 1.0:
                self.get_logger().info(
                    f'  当前=({current_x:.2f}, {current_y:.2f}), 剩余主轴={remaining:.2f}m, '
                    f'横向误差={cross_error:.2f}m, world_v=({vx_world:.2f}, {vy_world:.2f})'
                )
                last_log_time = now

            time.sleep(dt)

    def run_waypoints(self):
        try:
            for index, (x, y) in enumerate(self.waypoints, 1):
                self.drive_to_waypoint(index, x, y)
            self.publish_stop(2.0)
            self.get_logger().info('全部航点完成，车辆已停车')
        finally:
            self.publish_stop(0.8)
            rclpy.shutdown()


def main():
    waypoint_mode, ros_args = parse_cli_args(sys.argv)
    rclpy.init(args=ros_args)
    try:
        AutoMapping(waypoint_mode=waypoint_mode)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f'Error: {exc}')
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
