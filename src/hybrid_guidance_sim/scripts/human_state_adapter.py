#!/usr/bin/env python3

import math

import rclpy

from rclpy.node import Node

from nav_msgs.msg import Odometry

from geometry_msgs.msg import TransformStamped

from gazebo_msgs.srv import GetEntityState

from tf2_ros import TransformBroadcaster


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


def yaw_to_quaternion(yaw):

    half = 0.5 * yaw

    return (
        0.0,
        0.0,
        math.sin(half),
        math.cos(half)
    )


def wrap_angle(angle):

    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


class HumanStateAdapter(Node):

    def __init__(self):

        super().__init__(
            'human_state_adapter'
        )

        self.declare_parameter(
            'dog_entity',
            'go2'
        )

        self.declare_parameter(
            'odom_frame',
            'odom'
        )

        self.declare_parameter(
            'human_frame',
            'human_base'
        )

        self.dog_entity = str(
            self.get_parameter(
                'dog_entity'
            ).value
        )

        self.odom_frame = str(
            self.get_parameter(
                'odom_frame'
            ).value
        )

        self.human_frame = str(
            self.get_parameter(
                'human_frame'
            ).value
        )


        #
        # Gazebo human state:
        # numerically in world coordinates.
        #
        self.human_raw_sub = (
            self.create_subscription(
                Odometry,
                '/human/odom_raw',
                self.human_raw_callback,
                20
            )
        )


        #
        # Real Go2 odometry used by planner.
        #
        self.dog_odom_sub = (
            self.create_subscription(
                Odometry,
                '/odom',
                self.dog_odom_callback,
                20
            )
        )


        self.human_pub = (
            self.create_publisher(
                Odometry,
                '/human/odom',
                20
            )
        )


        self.tf_broadcaster = (
            TransformBroadcaster(self)
        )


        #
        # Gazebo ground-truth pose for Go2.
        #
        self.get_entity_client = (
            self.create_client(
                GetEntityState,
                '/get_entity_state'
            )
        )


        self.human_raw = None
        self.dog_odom = None
        self.dog_world_state = None

        self.pending_request = False


        self.timer = self.create_timer(
            0.05,
            self.request_dog_world_state
        )


        self.get_logger().info(
            'Human state adapter started: '
            'world -> Go2 odom'
        )


    def human_raw_callback(
        self,
        msg
    ):

        self.human_raw = msg

        self.publish_converted_state()


    def dog_odom_callback(
        self,
        msg
    ):

        self.dog_odom = msg


    def request_dog_world_state(self):

        if self.pending_request:
            return

        if not self.get_entity_client.service_is_ready():
            return

        request = GetEntityState.Request()

        request.name = self.dog_entity
        request.reference_frame = 'world'

        self.pending_request = True

        future = (
            self.get_entity_client.call_async(
                request
            )
        )

        future.add_done_callback(
            self.dog_world_callback
        )


    def dog_world_callback(
        self,
        future
    ):

        self.pending_request = False

        try:
            response = future.result()

        except Exception as exc:

            self.get_logger().warning(
                f'get_entity_state failed: {exc}'
            )

            return


        if not response.success:

            self.get_logger().warning(
                f'Cannot get Gazebo state for '
                f'{self.dog_entity}'
            )

            return


        self.dog_world_state = (
            response.state
        )

        self.publish_converted_state()


    def publish_converted_state(self):

        if self.human_raw is None:
            return

        if self.dog_odom is None:
            return

        if self.dog_world_state is None:
            return


        #
        # Dog pose in Gazebo world:
        #
        # ^W T_D
        #
        wd = self.dog_world_state.pose

        dog_world_x = wd.position.x
        dog_world_y = wd.position.y

        dog_world_yaw = (
            quaternion_to_yaw(
                wd.orientation
            )
        )


        #
        # Dog pose in planner odom:
        #
        # ^O T_D
        #
        od = self.dog_odom.pose.pose

        dog_odom_x = od.position.x
        dog_odom_y = od.position.y

        dog_odom_yaw = (
            quaternion_to_yaw(
                od.orientation
            )
        )


        #
        # Human pose in Gazebo world:
        #
        # ^W T_H
        #
        hw = self.human_raw.pose.pose

        human_world_x = hw.position.x
        human_world_y = hw.position.y

        human_world_yaw = (
            quaternion_to_yaw(
                hw.orientation
            )
        )


        #
        # ^O T_W =
        # ^O T_D * inverse(^W T_D)
        #
        delta_yaw = wrap_angle(
            dog_odom_yaw -
            dog_world_yaw
        )

        c = math.cos(delta_yaw)
        s = math.sin(delta_yaw)


        #
        # First express human relative to dog
        # in world coordinates.
        #
        dx_world = (
            human_world_x -
            dog_world_x
        )

        dy_world = (
            human_world_y -
            dog_world_y
        )


        #
        # Rotate that displacement into odom,
        # then anchor it at the current dog
        # odometry pose.
        #
        human_odom_x = (
            dog_odom_x +
            c * dx_world -
            s * dy_world
        )

        human_odom_y = (
            dog_odom_y +
            s * dx_world +
            c * dy_world
        )

        human_odom_yaw = wrap_angle(
            human_world_yaw +
            delta_yaw
        )


        output = Odometry()

        output.header.stamp = (
            self.get_clock().
            now().to_msg()
        )

        output.header.frame_id = (
            self.odom_frame
        )

        output.child_frame_id = (
            self.human_frame
        )


        output.pose.pose.position.x = (
            human_odom_x
        )

        output.pose.pose.position.y = (
            human_odom_y
        )

        output.pose.pose.position.z = 0.0


        qx, qy, qz, qw = (
            yaw_to_quaternion(
                human_odom_yaw
            )
        )

        output.pose.pose.orientation.x = qx
        output.pose.pose.orientation.y = qy
        output.pose.pose.orientation.z = qz
        output.pose.pose.orientation.w = qw


        #
        # Copy pose covariance.
        #
        output.pose.covariance = list(
            self.human_raw.pose.covariance
        )


        #
        # PlanarMove twist is expressed in its
        # model/body coordinates for our current
        # use. Keep x/y values and angular z.
        #
        output.twist.twist.linear.x = (
            self.human_raw.
            twist.twist.linear.x
        )

        output.twist.twist.linear.y = (
            self.human_raw.
            twist.twist.linear.y
        )

        output.twist.twist.angular.z = (
            self.human_raw.
            twist.twist.angular.z
        )

        output.twist.covariance = list(
            self.human_raw.twist.covariance
        )


        self.human_pub.publish(
            output
        )


        #
        # Publish the correct planner TF:
        #
        # odom -> human_base
        #
        tf_msg = TransformStamped()

        tf_msg.header = output.header

        tf_msg.child_frame_id = (
            self.human_frame
        )

        tf_msg.transform.translation.x = (
            human_odom_x
        )

        tf_msg.transform.translation.y = (
            human_odom_y
        )

        tf_msg.transform.translation.z = 0.0

        tf_msg.transform.rotation = (
            output.pose.pose.orientation
        )

        self.tf_broadcaster.sendTransform(
            tf_msg
        )


def main(args=None):

    rclpy.init(args=args)

    node = HumanStateAdapter()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()

