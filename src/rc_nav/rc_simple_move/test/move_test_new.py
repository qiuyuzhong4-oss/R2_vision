#!/usr/bin/env python3
"""
测试脚本：演示如何使用 rc_simple_move 节点
支持切换 PID 和 NAV 两种控制模式
"""

import rclpy
from rclpy.node import Node
from rc_msgs.msg import NavGoal, NavStatus
from geometry_msgs.msg import PoseStamped, Twist
import sys


class SimpleMoveTest(Node):
    def __init__(self):
        super().__init__('simple_move_test')

        # 发布者
        self.goal_pub = self.create_publisher(NavGoal, '/nav_goal', 10)

        # 订阅者
        self.status_sub = self.create_subscription(
            NavStatus, '/nav_status', self.status_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseStamped, '/current_pose', self.pose_callback, 10)
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        self.current_status = None
        self.current_pose = None
        self.current_cmd_vel = None

        self.get_logger().info('SimpleMoveTest 节点已启动')
        self.get_logger().info('命令:')
        self.get_logger().info('  pid <x> <y> <angle> [max_speed] [tolerance]  - PID 模式导航')
        self.get_logger().info('  nav <x> <y> <angle>                          - NAV 模式导航')
        self.get_logger().info('  status                                       - 显示当前状态')
        self.get_logger().info('  quit                                         - 退出')

    def status_callback(self, msg):
        self.current_status = msg

    def pose_callback(self, msg):
        self.current_pose = msg

    def cmd_vel_callback(self, msg):
        self.current_cmd_vel = msg

    def send_goal(self, mode, x, y, angle, max_speed=2.0, tolerance=0.1):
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
            f'发送目标 [{mode_name}]: x={x:.2f}, y={y:.2f}, angle={angle:.2f}, '
            f'max_speed={max_speed:.2f}, tolerance={tolerance:.2f}')

    def show_status(self):
        """显示当前状态"""
        if self.current_pose:
            pose = self.current_pose.pose
            self.get_logger().info(
                f'当前位置: x={pose.position.x:.2f}, y={pose.position.y:.2f}')
        else:
            self.get_logger().info('当前位置: 未知')

        if self.current_status:
            status_names = {
                0: 'IDLE',
                1: 'NAVIGATING',
                2: 'REACHED',
                3: 'FAILED'
            }
            status_name = status_names.get(self.current_status.status, 'UNKNOWN')
            self.get_logger().info(
                f'导航状态: {status_name}, 距离={self.current_status.distance:.2f}m, '
                f'信息={self.current_status.message}')
        else:
            self.get_logger().info('导航状态: 未知')

        if self.current_cmd_vel:
            vel = self.current_cmd_vel
            self.get_logger().info(
                f'控制指令: vx={vel.linear.x:.2f}, vy={vel.linear.y:.2f}, wz={vel.angular.z:.2f}')
        else:
            self.get_logger().info('控制指令: 未知')


def main():
    rclpy.init()
    node = SimpleMoveTest()

    # 创建一个线程来处理 ROS 回调
    import threading
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print("\n=== RM Simple Move 测试工具 ===\n")

    while True:
        try:
            cmd = input(">>> ").strip().split()

            if not cmd:
                continue

            if cmd[0] == 'quit' or cmd[0] == 'q':
                break

            elif cmd[0] == 'pid':
                if len(cmd) < 4:
                    print("用法: pid <x> <y> <angle> [max_speed] [tolerance]")
                    continue

                x = float(cmd[1])
                y = float(cmd[2])
                angle = float(cmd[3])
                max_speed = float(cmd[4]) if len(cmd) > 4 else 2.0
                tolerance = float(cmd[5]) if len(cmd) > 5 else 0.1

                node.send_goal(0, x, y, angle, max_speed, tolerance)

            elif cmd[0] == 'nav':
                if len(cmd) < 4:
                    print("用法: nav <x> <y> <angle>")
                    continue

                x = float(cmd[1])
                y = float(cmd[2])
                angle = float(cmd[3])

                node.send_goal(1, x, y, angle)

            elif cmd[0] == 'status' or cmd[0] == 's':
                node.show_status()

            else:
                print(f"未知命令: {cmd[0]}")
                print("可用命令: pid, nav, status, quit")

        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"错误: {e}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
