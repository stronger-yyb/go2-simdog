#!/usr/bin/env python3

import math

import rclpy

from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from geometry_msgs.msg import Twist

from nav_msgs.msg import Odometry
from nav_msgs.msg import Path

from std_msgs.msg import Float64


def wrap_angle(angle):
    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (
        q.w * q.z +
        q.x * q.y
    )

    cosy_cosp = 1.0 - 2.0 * (
        q.y * q.y +
        q.z * q.z
    )

    return math.atan2(
        siny_cosp,
        cosy_cosp
    )


class HumanPathFollower(Node):

    def __init__(self):

        super().__init__(
            'human_path_follower'
        )

        self.declare_parameter(
            'lookahead_distance',
            0.50
        )

        self.declare_parameter(
            'yaw_gain',
            1.8
        )

        self.declare_parameter(
            'max_yaw_rate',
            0.60
        )

        self.declare_parameter(
            'max_speed',
            0.70
        )

        self.declare_parameter(
            'goal_tolerance',
            0.15
        )

        self.declare_parameter(
            'state_timeout',
            0.30
        )

        self.declare_parameter(
            'plan_timeout',
            0.50
        )


        self.lookahead_distance = float(
            self.get_parameter(
                'lookahead_distance'
            ).value
        )

        self.yaw_gain = float(
            self.get_parameter(
                'yaw_gain'
            ).value
        )

        self.max_yaw_rate = float(
            self.get_parameter(
                'max_yaw_rate'
            ).value
        )

        self.max_speed = float(
            self.get_parameter(
                'max_speed'
            ).value
        )

        self.goal_tolerance = float(
            self.get_parameter(
                'goal_tolerance'
            ).value
        )

        self.state_timeout = float(
            self.get_parameter(
                'state_timeout'
            ).value
        )

        self.plan_timeout = float(
            self.get_parameter(
                'plan_timeout'
            ).value
        )


        transient_qos = QoSProfile(
            depth=1
        )

        transient_qos.reliability = (
            ReliabilityPolicy.RELIABLE
        )

        transient_qos.durability = (
            DurabilityPolicy.TRANSIENT_LOCAL
        )


        self.path_sub = self.create_subscription(
            Path,
            '/guidance/selected_human_path',
            self.path_callback,
            transient_qos
        )


        self.speed_sub = self.create_subscription(
            Float64,
            '/guidance/selected_human_speed',
            self.speed_callback,
            transient_qos
        )


        self.odom_sub = self.create_subscription(
            Odometry,
            '/human/odom',
            self.odom_callback,
            10
        )


        self.cmd_pub = self.create_publisher(
            Twist,
            '/human/cmd_vel',
            10
        )


        self.path = None

        self.selected_speed = 0.0

        self.odom = None


        self.last_path_time = None

        self.last_speed_time = None

        self.last_odom_time = None


        self.timer = self.create_timer(
            0.05,
            self.control
        )


        self.get_logger().info(
            'Human path follower ready'
        )


    def path_callback(self, msg):

        self.path = msg

        self.last_path_time = (
            self.get_clock().now()
        )


    def speed_callback(self, msg):

        self.selected_speed = max(
            0.0,
            min(
                float(msg.data),
                self.max_speed
            )
        )

        self.last_speed_time = (
            self.get_clock().now()
        )


    def odom_callback(self, msg):

        self.odom = msg

        self.last_odom_time = (
            self.get_clock().now()
        )


    def publish_stop(self):

        self.cmd_pub.publish(
            Twist()
        )


    def is_fresh(
        self,
        timestamp,
        timeout
    ):

        if timestamp is None:
            return False

        age = (
            self.get_clock().now() -
            timestamp
        ).nanoseconds * 1e-9

        return age <= timeout


    def find_nearest_index(
        self,
        x,
        y
    ):

        best_index = 0

        best_distance_sq = float('inf')

        for i, pose_stamped in enumerate(
            self.path.poses
        ):

            px = (
                pose_stamped.pose.position.x
            )

            py = (
                pose_stamped.pose.position.y
            )

            dx = px - x
            dy = py - y

            distance_sq = (
                dx * dx +
                dy * dy
            )

            if distance_sq < best_distance_sq:

                best_distance_sq = (
                    distance_sq
                )

                best_index = i

        return best_index


    def find_lookahead_index(
        self,
        start_index
    ):

        accumulated = 0.0

        for i in range(
            start_index + 1,
            len(self.path.poses)
        ):

            p0 = (
                self.path.poses[
                    i - 1
                ].pose.position
            )

            p1 = (
                self.path.poses[
                    i
                ].pose.position
            )

            accumulated += math.hypot(
                p1.x - p0.x,
                p1.y - p0.y
            )

            if (
                accumulated >=
                self.lookahead_distance
            ):
                return i

        return len(
            self.path.poses
        ) - 1


    def control(self):

        if self.odom is None:
            self.publish_stop()
            return


        if self.path is None:
            self.publish_stop()
            return


        if len(self.path.poses) < 2:
            self.publish_stop()
            return


        if not self.is_fresh(
            self.last_odom_time,
            self.state_timeout
        ):
            self.publish_stop()
            return


        if not self.is_fresh(
            self.last_path_time,
            self.plan_timeout
        ):
            self.publish_stop()
            return


        if not self.is_fresh(
            self.last_speed_time,
            self.plan_timeout
        ):
            self.publish_stop()
            return


        x = (
            self.odom.pose.pose.position.x
        )

        y = (
            self.odom.pose.pose.position.y
        )

        yaw = quaternion_to_yaw(
            self.odom.pose.pose.orientation
        )


        final_position = (
            self.path.poses[-1].
            pose.position
        )

        final_distance = math.hypot(
            final_position.x - x,
            final_position.y - y
        )

        if (
            final_distance <=
            self.goal_tolerance
        ):
            self.publish_stop()
            return


        nearest_index = (
            self.find_nearest_index(
                x,
                y
            )
        )

        target_index = (
            self.find_lookahead_index(
                nearest_index
            )
        )

        target = (
            self.path.poses[
                target_index
            ].pose.position
        )


        target_heading = math.atan2(
            target.y - y,
            target.x - x
        )

        heading_error = wrap_angle(
            target_heading - yaw
        )


        angular_velocity = (
            self.yaw_gain *
            heading_error
        )

        angular_velocity = max(
            -self.max_yaw_rate,
            min(
                angular_velocity,
                self.max_yaw_rate
            )
        )


        speed = min(
            self.selected_speed,
            self.max_speed
        )


        #
        # 大航向误差时自动降低前进速度。
        #
        heading_scale = max(
            0.20,
            math.cos(
                min(
                    abs(heading_error),
                    math.pi / 2.0
                )
            )
        )

        speed *= heading_scale


        cmd = Twist()

        cmd.linear.x = speed

        cmd.linear.y = 0.0

        cmd.angular.z = (
            angular_velocity
        )


        self.cmd_pub.publish(cmd)


def main(args=None):

    rclpy.init(args=args)

    node = HumanPathFollower()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.publish_stop()

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
