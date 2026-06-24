#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped, PoseStamped
import tf2_ros
from tf2_ros import TransformException


class PoseTransformNode(Node):
    def __init__(self):
        super().__init__('pose_transform_node')

        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("input_topic", "/fruit_center")
        self.declare_parameter("output_topic", "/hand_position")
        self.target_frame = self.get_parameter("target_frame").value
        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.sub = self.create_subscription(
            PointStamped,
            self.input_topic,
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            PoseStamped,
            self.output_topic,
            10
        )

        self.get_logger().info(
            f"TF convert node started: {self.input_topic} -> "
            f"{self.output_topic} ({self.target_frame})"
        )

    def callback(self, msg):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                msg.header.frame_id,
                rclpy.time.Time()
            )
            transformed_point = tf2_geometry_msgs.do_transform_point(msg, transform)

            pose = PoseStamped()
            pose.header = transformed_point.header
            pose.pose.position.x = transformed_point.point.x
            pose.pose.position.y = transformed_point.point.y
            pose.pose.position.z = transformed_point.point.z
            pose.pose.orientation.w = 1.0

            self.pub.publish(pose)

        except TransformException as ex:
            self.get_logger().warn(f"TF failed: {ex}")


def main():
    rclpy.init()
    node = PoseTransformNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
