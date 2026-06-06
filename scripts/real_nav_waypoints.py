#!/usr/bin/env python3
"""
Real Robot Navigation Waypoints Execution

Loads waypoints from YAML and navigates the real robot through each point.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import yaml
import os
import time


class RealNavWaypoints(Node):
    def __init__(self):
        super().__init__('real_nav_waypoints')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('wait_after_reach', 1.0)
        self.declare_parameter('loop', False)

        self.waypoints_file = self.get_parameter('waypoints_file').value
        self.wait_after_reach = self.get_parameter('wait_after_reach').value
        self.loop = self.get_parameter('loop').value

        self.waypoints = []
        self.current_index = 0
        self.goal_handle = None
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def load_waypoints(self):
        if not self.waypoints_file:
            self.get_logger().error('waypoints_file parameter not set')
            return False

        file_path = os.path.expanduser(self.waypoints_file)
        if not os.path.exists(file_path):
            self.get_logger().error(f'File not found: {file_path}')
            return False

        try:
            with open(file_path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f)

            if 'waypoints' in data:
                self.waypoints = data['waypoints']
            else:
                self.get_logger().error('No waypoints field in YAML')
                return False

            self.get_logger().info(f'Loaded {len(self.waypoints)} waypoints')
            return True

        except Exception as e:
            self.get_logger().error(f'Failed to load file: {e}')
            return False

    def wait_for_server(self):
        self.get_logger().info('Waiting for Nav2 Action server...')
        if not self.action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 Action server not available')
            return False
        self.get_logger().info('Nav2 Action server ready')
        return True

    def create_pose(self, wp):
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
        if index >= len(self.waypoints):
            return False

        wp = self.waypoints[index]
        self.get_logger().info(f'Navigating to waypoint {index + 1}/{len(self.waypoints)}: x={wp["x"]}, y={wp["y"]}')

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_pose(wp)

        self.goal_handle = None
        future = self.action_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda f: self.goal_response_callback(f, index))
        return True

    def goal_response_callback(self, future, index):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().error(f'Waypoint {index + 1} goal rejected')
            self.execute_next()
            return

        self.get_logger().info(f'Waypoint {index + 1} goal accepted')
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self.goal_result_callback(f, index))

    def goal_result_callback(self, future, index):
        status = future.result().status

        if status == 4:
            self.get_logger().info(f'Waypoint {index + 1} reached')
            wp = self.waypoints[index]
            wait_time = wp.get('wait_time', self.wait_after_reach)
            if wait_time > 0:
                self.get_logger().info(f'Waiting {wait_time} seconds...')
                time.sleep(wait_time)
            self.execute_next()
        else:
            self.get_logger().warn(f'Waypoint {index + 1} navigation incomplete (status={status})')
            self.execute_next()

    def execute_next(self):
        self.current_index += 1
        if self.current_index < len(self.waypoints):
            time.sleep(0.5)
            self.navigate_to(self.current_index)
        else:
            if self.loop:
                self.get_logger().info('=== Loop: restarting from waypoint 1 ===')
                self.current_index = 0
                time.sleep(1.0)
                self.navigate_to(0)
            else:
                self.get_logger().info('=== All waypoints completed ===')
                rclpy.shutdown()

    def run(self):
        if not self.load_waypoints():
            return

        if not self.wait_for_server():
            return

        if not self.waypoints:
            self.get_logger().warn('No waypoints loaded')
            return

        self.get_logger().info('Starting waypoint navigation...')
        self.navigate_to(0)


def main(args=None):
    rclpy.init(args=args)
    nav = RealNavWaypoints()
    nav.run()

    if rclpy.ok():
        rclpy.spin(nav)

    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
