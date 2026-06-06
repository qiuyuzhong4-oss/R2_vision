#!/usr/bin/env python3

import math

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class GazeboModelTfNode(Node):
    def __init__(self):
        super().__init__("gazebo_model_tf")

        self.declare_parameter("entity_name", "R2")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("flat_frame", "")
        self.declare_parameter("flat_frame_z", 0.0)
        self.declare_parameter("publish_odom", True)
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("extra_odom_topic", "")

        self.entity_name = self.get_parameter("entity_name").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.flat_frame = self.get_parameter("flat_frame").value
        self.flat_frame_z = float(self.get_parameter("flat_frame_z").value)
        self.publish_odom = bool(self.get_parameter("publish_odom").value)
        odom_topic = self.get_parameter("odom_topic").value
        extra_odom_topic = self.get_parameter("extra_odom_topic").value

        self.tf_broadcaster = TransformBroadcaster(self)
        odom_topics = []
        if self.publish_odom:
            for topic in (odom_topic, extra_odom_topic):
                if topic and topic not in odom_topics:
                    odom_topics.append(topic)
        self.odom_pubs = [self.create_publisher(Odometry, topic, 10) for topic in odom_topics]
        self.state_sub = self.create_subscription(ModelStates, "/gazebo/model_states", self.state_callback, 10)
        self.warned_missing_entity = False

        self.get_logger().info(
            f"Publishing Gazebo model TF for {self.entity_name}: {self.odom_frame} -> {self.base_frame}"
        )
        if self.flat_frame:
            self.get_logger().info(
                f"Publishing flat scan TF for {self.entity_name}: {self.odom_frame} -> {self.flat_frame}"
            )

    def state_callback(self, msg):
        try:
            index = msg.name.index(self.entity_name)
        except ValueError:
            if not self.warned_missing_entity:
                self.get_logger().warn(f"Gazebo entity '{self.entity_name}' not found in /gazebo/model_states")
                self.warned_missing_entity = True
            return

        stamp = self.get_clock().now().to_msg()
        pose = msg.pose[index]
        twist = msg.twist[index]

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(transform)

        if self.flat_frame:
            yaw = yaw_from_quaternion(pose.orientation)
            flat_transform = TransformStamped()
            flat_transform.header.stamp = stamp
            flat_transform.header.frame_id = self.odom_frame
            flat_transform.child_frame_id = self.flat_frame
            flat_transform.transform.translation.x = pose.position.x
            flat_transform.transform.translation.y = pose.position.y
            flat_transform.transform.translation.z = self.flat_frame_z
            flat_transform.transform.rotation.z = math.sin(yaw * 0.5)
            flat_transform.transform.rotation.w = math.cos(yaw * 0.5)
            self.tf_broadcaster.sendTransform(flat_transform)

        if not self.odom_pubs:
            return

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose = pose
        odom.twist.twist = twist
        for odom_pub in self.odom_pubs:
            odom_pub.publish(odom)


def main():
    rclpy.init()
    node = GazeboModelTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
