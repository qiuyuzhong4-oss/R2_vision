#!/usr/bin/env python3
"""
简单示例：演示如何在其他节点中使用 rc_simple_move
"""

import rclpy
from rclpy.node import Node
from rc_msgs.msg import NavGoal, NavStatus
from geometry_msgs.msg import PoseStamped


class DecisionNode(Node):
    """决策层节点示例"""

    def __init__(self):
        super().__init__('decision_node')

        # 发布者
        self.goal_pub = self.create_publisher(NavGoal, '/nav_goal', 10)

        # 订阅者
        self.status_sub = self.create_subscription(
            NavStatus, '/nav_status', self.status_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseStamped, '/current_pose', self.pose_callback, 10)

        self.current_status = None
        self.current_pose = None

        # 定时器：演示自动导航
        self.timer = self.create_timer(5.0, self.timer_callback)
        self.waypoint_index = 0

        # 航点列表 (使用 PID 模式)
        self.waypoints = [
            {'x': 1.0, 'y': 0.0, 'angle': 0.0},
            {'x': 1.0, 'y': 1.0, 'angle': 1.57},
            {'x': 0.0, 'y': 1.0, 'angle': 3.14},
            {'x': 0.0, 'y': 0.0, 'angle': 0.0},
        ]

        self.get_logger().info('决策节点已启动 - 使用 PID 模式自动巡航')

    def status_callback(self, msg):
        """接收导航状态"""
        self.current_status = msg
        if msg.status == 2:  # REACHED
            self.get_logger().info(f'已到达航点 {self.waypoint_index}')

    def pose_callback(self, msg):
        """接收当前位置"""
        self.current_pose = msg

    def send_goal(self, mode, x, y, angle, max_speed=1.5, tolerance=0.15):
        """发送目标点"""
        msg = NavGoal()
        msg.mode = mode
        msg.target_x = x
        msg.target_y = y
        msg.target_angle = angle
        msg.max_speed = max_speed
        msg.tolerance = tolerance

        self.goal_pub.publish(msg)
        mode_name = "PID" if mode == 0 else "NAV"
        self.get_logger().info(
            f'发送目标 {self.waypoint_index} [{mode_name}]: '
            f'x={x:.2f}, y={y:.2f}, angle={angle:.2f}')

    def timer_callback(self):
        """定时器回调：自动巡航"""
        # 检查是否到达当前航点
        if self.current_status and self.current_status.status == 2:
            # 切换到下一个航点
            self.waypoint_index = (self.waypoint_index + 1) % len(self.waypoints)

        # 发送当前航点 (PID 模式)
        wp = self.waypoints[self.waypoint_index]
        self.send_goal(0, wp['x'], wp['y'], wp['angle'])


def main():
    rclpy.init()
    node = DecisionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
