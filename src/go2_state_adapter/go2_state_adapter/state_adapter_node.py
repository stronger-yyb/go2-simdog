#!/usr/bin/env python3

import copy
import math
from typing import Tuple

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (
    Buffer,
    TransformBroadcaster,
    TransformException,
    TransformListener,
)


Quaternion = Tuple[float, float, float, float]
Vector3 = Tuple[float, float, float]


def normalize_quaternion(q: Quaternion) -> Quaternion:
    """Normalize a quaternion represented as x, y, z, w."""
    x, y, z, w = q

    norm = math.sqrt(
        x * x
        + y * y
        + z * z
        + w * w
    )

    if norm < 1.0e-12:
        raise ValueError("Quaternion norm is too small")

    return (
        x / norm,
        y / norm,
        z / norm,
        w / norm,
    )


def quaternion_multiply(
    q1: Quaternion,
    q2: Quaternion,
) -> Quaternion:
    """
    Compose two rotations.

    The returned quaternion represents:

        R_result = R_q1 * R_q2
    """
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2

    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quaternion_conjugate(q: Quaternion) -> Quaternion:
    """Return the conjugate of a unit quaternion."""
    x, y, z, w = q
    return -x, -y, -z, w


def rotate_vector(
    q: Quaternion,
    vector: Vector3,
) -> Vector3:
    """Rotate a vector by a unit quaternion."""
    qx, qy, qz, qw = q
    vx, vy, vz = vector

    # t = 2 * cross(q.xyz, vector)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)

    # rotated = vector + qw * t + cross(q.xyz, t)
    rx = vx + qw * tx + qy * tz - qz * ty
    ry = vy + qw * ty + qz * tx - qx * tz
    rz = vz + qw * tz + qx * ty - qy * tx

    return rx, ry, rz


def inverse_transform(
    translation: Vector3,
    rotation: Quaternion,
) -> Tuple[Vector3, Quaternion]:
    """
    Invert a rigid-body transform.

    Given:

        T_parent_child = (translation, rotation)

    Return:

        T_child_parent
    """
    normalized_rotation = normalize_quaternion(rotation)
    inverse_rotation = quaternion_conjugate(
        normalized_rotation
    )

    inverse_translation = rotate_vector(
        inverse_rotation,
        (
            -translation[0],
            -translation[1],
            -translation[2],
        ),
    )

    return inverse_translation, inverse_rotation


class Go2StateAdapter(Node):
    """
    Convert Gazebo ground-truth body odometry into:

        /planning/body_odom
        /planning/sensor_odom

    Optionally publish:

        world -> base_footprint

    The input odometry is interpreted as:

        T_world_base_link

    The existing robot TF provides:

        T_base_footprint_base_link

    Therefore:

        T_world_base_footprint
            =
        T_world_base_link
            *
        inverse(T_base_footprint_base_link)
    """

    def __init__(self) -> None:
        super().__init__("go2_state_adapter")

        # Input and output topics.
        self.declare_parameter(
            "input_odom_topic",
            "/odom/ground_truth",
        )
        self.declare_parameter(
            "body_odom_topic",
            "/planning/body_odom",
        )
        self.declare_parameter(
            "sensor_odom_topic",
            "/planning/sensor_odom",
        )

        # Coordinate frames.
        self.declare_parameter(
            "expected_fixed_frame",
            "world",
        )
        self.declare_parameter(
            "body_frame",
            "base_link",
        )
        self.declare_parameter(
            "footprint_frame",
            "base_footprint",
        )
        self.declare_parameter(
            "sensor_frame",
            "velodyne",
        )

        # Behavior.
        self.declare_parameter(
            "publish_world_tf",
            True,
        )
        self.declare_parameter(
            "tf_timeout",
            0.1,
        )
        self.declare_parameter(
            "publish_sensor_twist",
            False,
        )

        self.input_odom_topic = str(
            self.get_parameter(
                "input_odom_topic"
            ).value
        )
        self.body_odom_topic = str(
            self.get_parameter(
                "body_odom_topic"
            ).value
        )
        self.sensor_odom_topic = str(
            self.get_parameter(
                "sensor_odom_topic"
            ).value
        )

        self.expected_fixed_frame = str(
            self.get_parameter(
                "expected_fixed_frame"
            ).value
        )
        self.body_frame = str(
            self.get_parameter(
                "body_frame"
            ).value
        )
        self.footprint_frame = str(
            self.get_parameter(
                "footprint_frame"
            ).value
        )
        self.sensor_frame = str(
            self.get_parameter(
                "sensor_frame"
            ).value
        )

        self.publish_world_tf = bool(
            self.get_parameter(
                "publish_world_tf"
            ).value
        )
        self.tf_timeout = float(
            self.get_parameter(
                "tf_timeout"
            ).value
        )
        self.publish_sensor_twist = bool(
            self.get_parameter(
                "publish_sensor_twist"
            ).value
        )

        if self.body_frame == self.footprint_frame:
            raise ValueError(
                "body_frame and footprint_frame must be different"
            )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
        )
        self.tf_broadcaster = TransformBroadcaster(
            self
        )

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
        self.received_first_sensor_transform = False
        self.published_first_world_tf = False
        self.warned_frame_mismatch = False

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
            f"Body frame: {self.body_frame}"
        )
        self.get_logger().info(
            f"Footprint frame: {self.footprint_frame}"
        )
        self.get_logger().info(
            f"Sensor frame: {self.sensor_frame}"
        )
        self.get_logger().info(
            f"Publish world TF: {self.publish_world_tf}"
        )

    def resolve_fixed_frame(
        self,
        input_odom: Odometry,
    ) -> str:
        """
        Resolve the global frame without silently renaming
        a non-empty, inconsistent frame.
        """
        input_frame = input_odom.header.frame_id

        if (
            self.expected_fixed_frame
            and input_frame
            and input_frame != self.expected_fixed_frame
            and not self.warned_frame_mismatch
        ):
            self.get_logger().warning(
                f"Input frame is '{input_frame}', expected "
                f"'{self.expected_fixed_frame}'. "
                "The input coordinates will not be renamed."
            )
            self.warned_frame_mismatch = True

        if input_frame:
            return input_frame

        if self.expected_fixed_frame:
            self.get_logger().warning(
                "Ground-truth odometry frame_id is empty; "
                f"using configured frame '{self.expected_fixed_frame}'.",
                throttle_duration_sec=5.0,
            )
            return self.expected_fixed_frame

        return ""

    def publish_world_to_footprint(
        self,
        input_odom: Odometry,
        fixed_frame: str,
        body_orientation_world: Quaternion,
    ) -> None:
        """
        Publish:

            fixed_frame -> base_footprint

        Input odometry provides:

            T_fixed_base_link

        Existing TF provides:

            T_base_footprint_base_link

        Therefore:

            T_fixed_base_footprint
                =
            T_fixed_base_link
                *
            inverse(T_base_footprint_base_link)
        """
        if not self.publish_world_tf:
            return

        if not fixed_frame:
            self.get_logger().warning(
                "Cannot publish world TF because the fixed frame is empty",
                throttle_duration_sec=5.0,
            )
            return

        try:
            # lookup_transform(target, source) returns:
            #
            #     T_target_source
            #
            # Therefore this is:
            #
            #     T_base_footprint_base_link
            footprint_to_body = (
                self.tf_buffer.lookup_transform(
                    self.footprint_frame,
                    self.body_frame,
                    Time(),
                    timeout=Duration(
                        seconds=self.tf_timeout
                    ),
                )
            )
        except TransformException as error:
            self.get_logger().warning(
                f"Cannot obtain transform "
                f"{self.footprint_frame} -> "
                f"{self.body_frame}: {error}",
                throttle_duration_sec=5.0,
            )
            return

        translation_footprint_body = (
            float(
                footprint_to_body
                .transform
                .translation
                .x
            ),
            float(
                footprint_to_body
                .transform
                .translation
                .y
            ),
            float(
                footprint_to_body
                .transform
                .translation
                .z
            ),
        )

        try:
            orientation_footprint_body = (
                normalize_quaternion(
                    (
                        float(
                            footprint_to_body
                            .transform
                            .rotation
                            .x
                        ),
                        float(
                            footprint_to_body
                            .transform
                            .rotation
                            .y
                        ),
                        float(
                            footprint_to_body
                            .transform
                            .rotation
                            .z
                        ),
                        float(
                            footprint_to_body
                            .transform
                            .rotation
                            .w
                        ),
                    )
                )
            )
        except ValueError as error:
            self.get_logger().warning(
                "Cannot publish world TF because "
                f"base_footprint -> base_link has "
                f"an invalid rotation: {error}",
                throttle_duration_sec=5.0,
            )
            return

        # Compute:
        #
        #     T_base_link_base_footprint
        translation_body_footprint, orientation_body_footprint = (
            inverse_transform(
                translation_footprint_body,
                orientation_footprint_body,
            )
        )

        translation_world_body = (
            float(
                input_odom.pose.pose.position.x
            ),
            float(
                input_odom.pose.pose.position.y
            ),
            float(
                input_odom.pose.pose.position.z
            ),
        )

        # Rotate the base_link -> base_footprint displacement
        # into the fixed/world frame.
        footprint_offset_world = rotate_vector(
            body_orientation_world,
            translation_body_footprint,
        )

        translation_world_footprint = (
            translation_world_body[0]
            + footprint_offset_world[0],
            translation_world_body[1]
            + footprint_offset_world[1],
            translation_world_body[2]
            + footprint_offset_world[2],
        )

        orientation_world_footprint = (
            normalize_quaternion(
                quaternion_multiply(
                    body_orientation_world,
                    orientation_body_footprint,
                )
            )
        )

        world_to_footprint = TransformStamped()
        world_to_footprint.header.stamp = (
            input_odom.header.stamp
        )
        world_to_footprint.header.frame_id = fixed_frame
        world_to_footprint.child_frame_id = (
            self.footprint_frame
        )

        world_to_footprint.transform.translation.x = (
            translation_world_footprint[0]
        )
        world_to_footprint.transform.translation.y = (
            translation_world_footprint[1]
        )
        world_to_footprint.transform.translation.z = (
            translation_world_footprint[2]
        )

        world_to_footprint.transform.rotation.x = (
            orientation_world_footprint[0]
        )
        world_to_footprint.transform.rotation.y = (
            orientation_world_footprint[1]
        )
        world_to_footprint.transform.rotation.z = (
            orientation_world_footprint[2]
        )
        world_to_footprint.transform.rotation.w = (
            orientation_world_footprint[3]
        )

        self.tf_broadcaster.sendTransform(
            world_to_footprint
        )

        if not self.published_first_world_tf:
            self.get_logger().info(
                f"Publishing dynamic TF "
                f"{fixed_frame} -> {self.footprint_frame}"
            )
            self.published_first_world_tf = True

    def publish_sensor_odometry(
        self,
        input_odom: Odometry,
        fixed_frame: str,
        body_orientation_world: Quaternion,
    ) -> None:
        """
        Compute and publish the LiDAR pose:

            T_world_sensor
                =
            T_world_body * T_body_sensor
        """
        try:
            # Returns T_body_sensor.
            body_to_sensor = (
                self.tf_buffer.lookup_transform(
                    self.body_frame,
                    self.sensor_frame,
                    Time(),
                    timeout=Duration(
                        seconds=self.tf_timeout
                    ),
                )
            )
        except TransformException as error:
            self.get_logger().warning(
                f"Cannot obtain transform "
                f"{self.body_frame} -> "
                f"{self.sensor_frame}: {error}",
                throttle_duration_sec=5.0,
            )
            return

        if not self.received_first_sensor_transform:
            self.get_logger().info(
                f"Obtained transform "
                f"{self.body_frame} -> "
                f"{self.sensor_frame}"
            )
            self.received_first_sensor_transform = True

        sensor_translation_body = (
            float(
                body_to_sensor
                .transform
                .translation
                .x
            ),
            float(
                body_to_sensor
                .transform
                .translation
                .y
            ),
            float(
                body_to_sensor
                .transform
                .translation
                .z
            ),
        )

        try:
            sensor_orientation_body = (
                normalize_quaternion(
                    (
                        float(
                            body_to_sensor
                            .transform
                            .rotation
                            .x
                        ),
                        float(
                            body_to_sensor
                            .transform
                            .rotation
                            .y
                        ),
                        float(
                            body_to_sensor
                            .transform
                            .rotation
                            .z
                        ),
                        float(
                            body_to_sensor
                            .transform
                            .rotation
                            .w
                        ),
                    )
                )
            )
        except ValueError as error:
            self.get_logger().warning(
                f"Invalid transform "
                f"{self.body_frame} -> "
                f"{self.sensor_frame}: {error}",
                throttle_duration_sec=5.0,
            )
            return

        rotated_sensor_offset = rotate_vector(
            body_orientation_world,
            sensor_translation_body,
        )

        sensor_orientation_world = (
            normalize_quaternion(
                quaternion_multiply(
                    body_orientation_world,
                    sensor_orientation_body,
                )
            )
        )

        sensor_odom = Odometry()
        sensor_odom.header = copy.deepcopy(
            input_odom.header
        )
        sensor_odom.header.frame_id = fixed_frame
        sensor_odom.child_frame_id = self.sensor_frame

        sensor_odom.pose.pose.position.x = (
            input_odom.pose.pose.position.x
            + rotated_sensor_offset[0]
        )
        sensor_odom.pose.pose.position.y = (
            input_odom.pose.pose.position.y
            + rotated_sensor_offset[1]
        )
        sensor_odom.pose.pose.position.z = (
            input_odom.pose.pose.position.z
            + rotated_sensor_offset[2]
        )

        sensor_odom.pose.pose.orientation.x = (
            sensor_orientation_world[0]
        )
        sensor_odom.pose.pose.orientation.y = (
            sensor_orientation_world[1]
        )
        sensor_odom.pose.pose.orientation.z = (
            sensor_orientation_world[2]
        )
        sensor_odom.pose.pose.orientation.w = (
            sensor_orientation_world[3]
        )

        sensor_odom.pose.covariance = copy.deepcopy(
            input_odom.pose.covariance
        )

        # The sensor linear velocity differs from the body velocity
        # when the sensor has a lever-arm offset. Keep it zero by
        # default unless explicitly requested.
        if self.publish_sensor_twist:
            sensor_odom.twist = copy.deepcopy(
                input_odom.twist
            )

        self.sensor_odom_pub.publish(
            sensor_odom
        )

    def odom_callback(
        self,
        input_odom: Odometry,
    ) -> None:
        if not self.received_first_odom:
            self.get_logger().info(
                "Received first Gazebo ground-truth "
                "odometry message"
            )
            self.received_first_odom = True

        fixed_frame = self.resolve_fixed_frame(
            input_odom
        )

        if not fixed_frame:
            self.get_logger().error(
                "Discarding odometry because no fixed "
                "frame is available"
            )
            return

        try:
            body_orientation = normalize_quaternion(
                (
                    float(
                        input_odom
                        .pose
                        .pose
                        .orientation
                        .x
                    ),
                    float(
                        input_odom
                        .pose
                        .pose
                        .orientation
                        .y
                    ),
                    float(
                        input_odom
                        .pose
                        .pose
                        .orientation
                        .z
                    ),
                    float(
                        input_odom
                        .pose
                        .pose
                        .orientation
                        .w
                    ),
                )
            )
        except ValueError as error:
            self.get_logger().error(
                "Discarding odometry with invalid "
                f"orientation: {error}"
            )
            return

        # ----------------------------------------------------------
        # Publish ground-truth base_link odometry.
        # ----------------------------------------------------------
        body_odom = copy.deepcopy(input_odom)
        body_odom.header.frame_id = fixed_frame
        body_odom.child_frame_id = self.body_frame

        body_odom.pose.pose.orientation.x = (
            body_orientation[0]
        )
        body_odom.pose.pose.orientation.y = (
            body_orientation[1]
        )
        body_odom.pose.pose.orientation.z = (
            body_orientation[2]
        )
        body_odom.pose.pose.orientation.w = (
            body_orientation[3]
        )

        self.body_odom_pub.publish(
            body_odom
        )

        # ----------------------------------------------------------
        # Connect the global frame to the existing robot TF tree.
        #
        # Do not publish world -> base_link directly because
        # base_link already has base_footprint as its parent.
        # ----------------------------------------------------------
        self.publish_world_to_footprint(
            input_odom=input_odom,
            fixed_frame=fixed_frame,
            body_orientation_world=body_orientation,
        )

        # ----------------------------------------------------------
        # Publish the LiDAR world pose for SCAN-Planner.
        # ----------------------------------------------------------
        self.publish_sensor_odometry(
            input_odom=input_odom,
            fixed_frame=fixed_frame,
            body_orientation_world=body_orientation,
        )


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
