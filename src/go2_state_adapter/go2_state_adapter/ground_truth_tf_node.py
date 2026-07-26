#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class GroundTruthTfNode(Node):
    """Publish the full Gazebo ground-truth pose as world -> base_link."""

    def __init__(self) -> None:
        super().__init__("ground_truth_tf_node")

        self.declare_parameter(
            "input_odom_topic",
            "/odom/ground_truth",
        )
        self.declare_parameter(
            "parent_frame",
            "world",
        )
        self.declare_parameter(
            "child_frame",
            "base_link",
        )

        input_topic = str(
            self.get_parameter("input_odom_topic").value
        )
        self.parent_frame = str(
            self.get_parameter("parent_frame").value
        )
        self.child_frame = str(
            self.get_parameter("child_frame").value
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        self.subscription = self.create_subscription(
            Odometry,
            input_topic,
            self.odom_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"Publishing full ground-truth TF "
            f"{self.parent_frame} -> {self.child_frame} "
            f"from {input_topic}"
        )

    def odom_callback(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        quaternion_norm = math.sqrt(
            orientation.x * orientation.x
            + orientation.y * orientation.y
            + orientation.z * orientation.z
            + orientation.w * orientation.w
        )

        if quaternion_norm < 1.0e-9:
            self.get_logger().warning(
                "Ignoring ground-truth pose with invalid quaternion"
            )
            return

        transform = TransformStamped()

        # 使用 Gazebo 仿真时间戳。
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.parent_frame
        transform.child_frame_id = self.child_frame

        # 完整三维位置，不将 z 清零。
        transform.transform.translation.x = float(position.x)
        transform.transform.translation.y = float(position.y)
        transform.transform.translation.z = float(position.z)

        # 完整三维姿态，不只提取 yaw。
        transform.transform.rotation.x = (
            float(orientation.x) / quaternion_norm
        )
        transform.transform.rotation.y = (
            float(orientation.y) / quaternion_norm
        )
        transform.transform.rotation.z = (
            float(orientation.z) / quaternion_norm
        )
        transform.transform.rotation.w = (
            float(orientation.w) / quaternion_norm
        )

        self.tf_broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GroundTruthTfNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
