#!/usr/bin/env python3

import copy
import math
from typing import Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


Quaternion = Tuple[float, float, float, float]
Vector3 = Tuple[float, float, float]


def normalize_quaternion(q: Quaternion) -> Quaternion:
    """Normalize a quaternion represented as x, y, z, w."""
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)

    if norm < 1e-12:
        raise ValueError("Quaternion norm is too small")

    return x / norm, y / norm, z / norm, w / norm


def quaternion_multiply(q1: Quaternion, q2: Quaternion) -> Quaternion:
    """Compose two quaternions: q_result = q1 * q2."""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2

    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def rotate_vector(q: Quaternion, vector: Vector3) -> Vector3:
    """Rotate a vector by a unit quaternion."""
    qx, qy, qz, qw = q
    vx, vy, vz = vector

    # Efficient quaternion-vector rotation:
    # t = 2 * cross(q.xyz, v)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)

    # v' = v + qw * t + cross(q.xyz, t)
    rx = vx + qw * tx + qy * tz - qz * ty
    ry = vy + qw * ty + qz * tx - qx * tz
    rz = vz + qw * tz + qx * ty - qy * tx

    return rx, ry, rz


class Go2StateAdapter(Node):
    """Convert Gazebo body odometry into body and sensor odometry."""

    def __init__(self) -> None:
        super().__init__("go2_state_adapter")

        self.declare_parameter("input_odom_topic", "/odom/ground_truth")
        self.declare_parameter("body_odom_topic", "/planning/body_odom")
        self.declare_parameter("sensor_odom_topic", "/planning/sensor_odom")

        self.declare_parameter("expected_fixed_frame", "world")
        self.declare_parameter("body_frame", "base_link")
        self.declare_parameter("sensor_frame", "velodyne")

        self.declare_parameter("tf_timeout", 0.1)
        self.declare_parameter("publish_sensor_twist", False)

        self.input_odom_topic = (
            self.get_parameter("input_odom_topic").get_parameter_value().string_value
        )
        self.body_odom_topic = (
            self.get_parameter("body_odom_topic").get_parameter_value().string_value
        )
        self.sensor_odom_topic = (
            self.get_parameter("sensor_odom_topic").get_parameter_value().string_value
        )

        self.expected_fixed_frame = (
            self.get_parameter("expected_fixed_frame")
            .get_parameter_value()
            .string_value
        )
        self.body_frame = (
            self.get_parameter("body_frame").get_parameter_value().string_value
        )
        self.sensor_frame = (
            self.get_parameter("sensor_frame").get_parameter_value().string_value
        )

        self.tf_timeout = (
            self.get_parameter("tf_timeout").get_parameter_value().double_value
        )
        self.publish_sensor_twist = (
            self.get_parameter("publish_sensor_twist")
            .get_parameter_value()
            .bool_value
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.body_odom_pub = self.create_publisher(
            Odometry,
            self.body_odom_topic,
            10,
        )
        self.sensor_odom_pub = self.create_publisher(
            Odometry,
            self.sensor_odom_topic,
            10,
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            self.input_odom_topic,
            self.odom_callback,
            10,
        )

        self.received_first_odom = False
        self.received_first_transform = False

        self.get_logger().info(
            f"Input odometry: {self.input_odom_topic}"
        )
        self.get_logger().info(
            f"Body output: {self.body_odom_topic}"
        )
        self.get_logger().info(
            f"Sensor output: {self.sensor_odom_topic}"
        )
        self.get_logger().info(
            f"Extrinsic transform: {self.body_frame} -> {self.sensor_frame}"
        )

    def odom_callback(self, input_odom: Odometry) -> None:
        if not self.received_first_odom:
            self.get_logger().info(
                "Received first Gazebo ground-truth odometry message"
            )
            self.received_first_odom = True

        input_frame = input_odom.header.frame_id

        if (
            self.expected_fixed_frame
            and input_frame
            and input_frame != self.expected_fixed_frame
        ):
            self.get_logger().warning(
                f"Input frame is '{input_frame}', expected "
                f"'{self.expected_fixed_frame}'. Coordinates will not be renamed."
            )

        try:
            body_orientation = normalize_quaternion(
                (
                    input_odom.pose.pose.orientation.x,
                    input_odom.pose.pose.orientation.y,
                    input_odom.pose.pose.orientation.z,
                    input_odom.pose.pose.orientation.w,
                )
            )
        except ValueError as error:
            self.get_logger().error(
                f"Discarding odometry with invalid orientation: {error}"
            )
            return

        # Body odometry is the Gazebo ground-truth pose of base_link.
        body_odom = copy.deepcopy(input_odom)
        body_odom.child_frame_id = self.body_frame

        body_odom.pose.pose.orientation.x = body_orientation[0]
        body_odom.pose.pose.orientation.y = body_orientation[1]
        body_odom.pose.pose.orientation.z = body_orientation[2]
        body_odom.pose.pose.orientation.w = body_orientation[3]

        self.body_odom_pub.publish(body_odom)

        try:
            # Static transform from robot body to LiDAR.
            body_to_sensor = self.tf_buffer.lookup_transform(
                self.body_frame,
                self.sensor_frame,
                Time(),
                timeout=Duration(seconds=self.tf_timeout),
            )
        except TransformException as error:
            self.get_logger().warning(
                f"Cannot obtain transform "
                f"{self.body_frame} -> {self.sensor_frame}: {error}",
                throttle_duration_sec=5.0,
            )
            return

        if not self.received_first_transform:
            self.get_logger().info(
                f"Obtained transform {self.body_frame} -> {self.sensor_frame}"
            )
            self.received_first_transform = True

        sensor_translation_body = (
            body_to_sensor.transform.translation.x,
            body_to_sensor.transform.translation.y,
            body_to_sensor.transform.translation.z,
        )

        sensor_orientation_body = normalize_quaternion(
            (
                body_to_sensor.transform.rotation.x,
                body_to_sensor.transform.rotation.y,
                body_to_sensor.transform.rotation.z,
                body_to_sensor.transform.rotation.w,
            )
        )

        # T_world_sensor = T_world_body * T_body_sensor
        rotated_sensor_offset = rotate_vector(
            body_orientation,
            sensor_translation_body,
        )

        sensor_orientation_world = normalize_quaternion(
            quaternion_multiply(
                body_orientation,
                sensor_orientation_body,
            )
        )

        sensor_odom = Odometry()
        sensor_odom.header = copy.deepcopy(input_odom.header)
        sensor_odom.child_frame_id = self.sensor_frame

        sensor_odom.pose.pose.position.x = (
            input_odom.pose.pose.position.x + rotated_sensor_offset[0]
        )
        sensor_odom.pose.pose.position.y = (
            input_odom.pose.pose.position.y + rotated_sensor_offset[1]
        )
        sensor_odom.pose.pose.position.z = (
            input_odom.pose.pose.position.z + rotated_sensor_offset[2]
        )

        sensor_odom.pose.pose.orientation.x = sensor_orientation_world[0]
        sensor_odom.pose.pose.orientation.y = sensor_orientation_world[1]
        sensor_odom.pose.pose.orientation.z = sensor_orientation_world[2]
        sensor_odom.pose.pose.orientation.w = sensor_orientation_world[3]

        sensor_odom.pose.covariance = copy.deepcopy(
            input_odom.pose.covariance
        )

        # SCAN-Planner's map integration mainly needs the sensor pose.
        # Sensor linear velocity differs slightly because the LiDAR has
        # an offset from base_link, so leave twist zero in the first stage.
        if self.publish_sensor_twist:
            sensor_odom.twist = copy.deepcopy(input_odom.twist)

        self.sensor_odom_pub.publish(sensor_odom)


def main(args=None) -> None:
    rclpy.init(args=args)

    node = Go2StateAdapter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()