#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import tf2_geometry_msgs
from geometry_msgs.msg import PoseStamped
import tf2_ros
from tf2_ros import TransformException


class PoseTransformNode(Node):
    def __init__(self):
        super().__init__('pose_transform_node')

        self.declare_parameter("target_frame", "base_link")
        self.target_frame = self.get_parameter("target_frame").value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.sub = self.create_subscription(
            PoseStamped,
            '/clicked_pose',
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            PoseStamped,
            '/position',
            10
        )

        self.get_logger().info("TF convert node started")

    def callback(self, msg):
        self.get_logger().info("callback called")
        try:
            now = self.get_clock().now()
            msg.header.stamp = (now - rclpy.duration.Duration(seconds=0.1)).to_msg()

            transformed = self.tf_buffer.transform(
                msg,
                self.target_frame,
                timeout=rclpy.duration.Duration(seconds=0.5)
            )

            self.pub.publish(transformed)

        except TransformException as ex:
            self.get_logger().warn(f"TF failed: {ex}")

def main():
    rclpy.init()
    node = PoseTransformNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()