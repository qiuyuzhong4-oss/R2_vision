#!/usr/bin/env python3
"""
路径点加载执行工具

功能：
1. 从 YAML 文件加载预定义的路径点
2. 依次执行导航到每个路径点
3. 支持到达后等待

使用方法：
    ros2 run rc_nav_bringup waypoint_loader.py --ros-args -p waypoints_file:=路径/to/文件.yaml

示例：
    ros2 run rc_nav_bringup waypoint_loader.py --ros-args \
        -p waypoints_file:=/home/user/桌面/26_R2_version/src/rc_nav/rc_nav_bringup/waypoints/RC_2026.yaml
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import yaml
import os
import time


class WaypointLoader(Node):
    def __init__(self):
        super().__init__('waypoint_loader')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('wait_after_reach', 1.0)
        self.declare_parameter('retry_count', 3)

        self.waypoints_file = self.get_parameter('waypoints_file').value
        self.wait_after_reach = self.get_parameter('wait_after_reach').value
        self.retry_count = self.get_parameter('retry_count').value

        self.waypoints = []
        self.current_index = 0
        self.goal_handle = None
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def load_waypoints(self):
        """从 YAML 文件加载路径点"""
        if not self.waypoints_file:
            self.get_logger().error('未指定 waypoints_file 参数')
            return False

        file_path = os.path.expanduser(self.waypoints_file)
        if not os.path.exists(file_path):
            self.get_logger().error(f'文件不存在: {file_path}')
            return False

        try:
            with open(file_path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f)

            if 'waypoints' in data:
                self.waypoints = data['waypoints']
            else:
                self.get_logger().error('YAML 文件中未找到 waypoints 字段')
                return False

            self.get_logger().info(f'成功加载 {len(self.waypoints)} 个路径点')
            return True

        except Exception as e:
            self.get_logger().error(f'加载文件失败: {e}')
            return False

    def wait_for_server(self):
        """等待 Nav2 Action 服务"""
        self.get_logger().info('等待 Nav2 Action 服务...')
        if not self.action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 Action 服务未就绪')
            return False
        self.get_logger().info('Nav2 Action 服务已就绪')
        return True

    def create_pose(self, wp):
        """从路径点创建 PoseStamped 消息"""
        import math
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = wp['x']
        pose.pose.position.y = wp['y']
        pose.pose.position.z = 0.0

        theta = wp.get('theta', 0.0)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(theta / 2.0)
        pose.pose.orientation.w = math.cos(theta / 2.0)

        return pose

    def navigate_to(self, index):
        """导航到指定索引的路径点"""
        if index >= len(self.waypoints):
            return False

        wp = self.waypoints[index]
        self.get_logger().info(f'导航到点 {index + 1}/{len(self.waypoints)}: x={wp["x"]}, y={wp["y"]}')

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_pose(wp)

        self.goal_handle = None
        future = self.action_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda f: self.goal_response_callback(f, index))
        return True

    def goal_response_callback(self, future, index):
        """处理目标响应"""
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().error(f'点 {index + 1} 目标被拒绝')
            self.execute_next()
            return

        self.get_logger().info(f'点 {index + 1} 目标已接受')
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self.goal_result_callback(f, index))

    def goal_result_callback(self, future, index):
        """处理导航结果"""
        status = future.result().status

        if status == 4:  # SUCCEEDED
            self.get_logger().info(f'点 {index + 1} 到达成功')
            wp = self.waypoints[index]
            wait_time = wp.get('wait_time', 0)
            if wait_time > 0:
                self.get_logger().info(f'等待 {wait_time} 秒...')
                time.sleep(wait_time)
            self.execute_next()
        else:
            self.get_logger().warn(f'点 {index + 1} 导航未成功完成 (status={status})')
            self.execute_next()

    def execute_next(self):
        """执行下一个路径点"""
        self.current_index += 1
        if self.current_index < len(self.waypoints):
            time.sleep(0.5)
            self.navigate_to(self.current_index)
        else:
            self.get_logger().info('=== 所有路径点执行完成 ===')
            rclpy.shutdown()

    def run(self):
        """启动路径执行"""
        if not self.load_waypoints():
            return

        if not self.wait_for_server():
            return

        if not self.waypoints:
            self.get_logger().warn('没有路径点')
            return

        self.get_logger().info('开始执行路径...')
        self.navigate_to(0)


def main(args=None):
    rclpy.init(args=args)
    loader = WaypointLoader()
    loader.run()

    if rclpy.ok():
        rclpy.spin(loader)

    loader.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
