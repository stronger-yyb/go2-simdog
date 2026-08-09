#!/usr/bin/env python3

import math

import rclpy

from rclpy.node import Node

from geometry_msgs.msg import Point

from nav_msgs.msg import Odometry

from visualization_msgs.msg import (
    Marker,
    MarkerArray,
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


class GuidanceGeometryMarkers(Node):

    def __init__(self):

        super().__init__(
            'guidance_geometry_markers'
        )

        # --- 参数声明 ---
        self.declare_parameter(
            'human_radius',
            0.48
        )

        self.declare_parameter(
            'dog_radius',
            0.50
        )

        self.declare_parameter(
            'leash_length',  # Lxy: 水平投影长度
            1.20
        )

        self.declare_parameter(
            'taut_tolerance',
            0.20
        )

        self.declare_parameter(
            'human_attachment_height',
            0.85
        )

        self.declare_parameter(
            'dog_attachment_height',
            0.315
        )

        # --- 读取参数 ---
        self.human_radius = float(
            self.get_parameter(
                'human_radius'
            ).value
        )

        self.dog_radius = float(
            self.get_parameter(
                'dog_radius'
            ).value
        )

        self.leash_length = float(
            self.get_parameter(
                'leash_length'
            ).value
        )

        self.taut_tolerance = float(
            self.get_parameter(
                'taut_tolerance'
            ).value
        )

        self.human_attachment_height = float(
            self.get_parameter(
                'human_attachment_height'
            ).value
        )

        self.dog_attachment_height = float(
            self.get_parameter(
                'dog_attachment_height'
            ).value
        )

        # --- 状态变量 ---
        self.human_odom = None
        self.dog_odom = None

        # --- 订阅与发布 ---
        self.human_sub = (
            self.create_subscription(
                Odometry,
                '/human/odom',
                self.human_callback,
                20
            )
        )

        self.dog_sub = (
            self.create_subscription(
                Odometry,
                '/odom',
                self.dog_callback,
                20
            )
        )

        self.marker_pub = (
            self.create_publisher(
                MarkerArray,
                '/guidance/geometry_markers',
                10
            )
        )

        self.timer = self.create_timer(
            0.05,
            self.publish_markers
        )


    def human_callback(
        self,
        msg
    ):
        self.human_odom = msg


    def dog_callback(
        self,
        msg
    ):
        self.dog_odom = msg


    def common_header(self):

        header = (
            self.human_odom.header
        )

        header.stamp = (
            self.get_clock().
            now().to_msg()
        )

        header.frame_id = 'odom'

        return header


    def publish_markers(self):

        if self.human_odom is None:
            return

        if self.dog_odom is None:
            return


        # --- 获取位置 ---
        hp = (
            self.human_odom.
            pose.pose.position
        )

        dp = (
            self.dog_odom.
            pose.pose.position
        )

        human_yaw = (
            quaternion_to_yaw(
                self.human_odom.
                pose.pose.orientation
            )
        )

        # --- 计算各种距离 ---
        dx = dp.x - hp.x
        dy = dp.y - hp.y

        # Lxy: 水平投影距离 (规划用)
        distance = math.hypot(dx, dy)

        # 垂直高度差
        vertical_difference = (
            self.dog_attachment_height -
            self.human_attachment_height
        )

        # L3D: 三维实体距离 (显示用)
        distance_3d = math.sqrt(
            dx * dx +
            dy * dy +
            vertical_difference *
            vertical_difference
        )

        # 水平绳长误差 (相对于 Lxy)
        leash_error = (
            distance -
            self.leash_length
        )

        # --- 期望狗位置 (基于 Lxy 和人的朝向) ---
        desired_dog_x = (
            hp.x +
            self.leash_length *
            math.cos(human_yaw)
        )

        desired_dog_y = (
            hp.y +
            self.leash_length *
            math.sin(human_yaw)
        )

        # --- 构建 MarkerArray ---
        markers = MarkerArray()
        header = self.common_header()

        # ============================================================
        # 0: Human 碰撞圆
        # ============================================================
        human_marker = Marker()
        human_marker.header = header
        human_marker.ns = 'guidance_geometry'
        human_marker.id = 0
        human_marker.type = Marker.CYLINDER
        human_marker.action = Marker.ADD
        human_marker.pose.position.x = hp.x
        human_marker.pose.position.y = hp.y
        human_marker.pose.position.z = 0.03
        human_marker.pose.orientation.w = 1.0
        human_marker.scale.x = 2.0 * self.human_radius
        human_marker.scale.y = 2.0 * self.human_radius
        human_marker.scale.z = 0.06
        human_marker.color.r = 0.20
        human_marker.color.g = 0.40
        human_marker.color.b = 1.00
        human_marker.color.a = 0.30
        markers.markers.append(human_marker)

        # ============================================================
        # 1: Dog 碰撞圆
        # ============================================================
        dog_marker = Marker()
        dog_marker.header = header
        dog_marker.ns = 'guidance_geometry'
        dog_marker.id = 1
        dog_marker.type = Marker.CYLINDER
        dog_marker.action = Marker.ADD
        dog_marker.pose.position.x = dp.x
        dog_marker.pose.position.y = dp.y
        dog_marker.pose.position.z = 0.03
        dog_marker.pose.orientation.w = 1.0
        dog_marker.scale.x = 2.0 * self.dog_radius
        dog_marker.scale.y = 2.0 * self.dog_radius
        dog_marker.scale.z = 0.06
        dog_marker.color.r = 0.10
        dog_marker.color.g = 0.90
        dog_marker.color.b = 0.20
        dog_marker.color.a = 0.30
        markers.markers.append(dog_marker)

        # ============================================================
        # 2: 黄色二维投影绳 (Lxy, z=0.10)
        # ============================================================
        rope_marker = Marker()
        rope_marker.header = header
        rope_marker.ns = 'guidance_geometry'
        rope_marker.id = 2
        rope_marker.type = Marker.LINE_STRIP
        rope_marker.action = Marker.ADD
        rope_marker.pose.orientation.w = 1.0
        rope_marker.scale.x = 0.035
        rope_marker.color.r = 1.00
        rope_marker.color.g = 0.72
        rope_marker.color.b = 0.05
        rope_marker.color.a = 1.00

        p0_2d = Point()
        p0_2d.x = hp.x
        p0_2d.y = hp.y
        p0_2d.z = 0.10

        p1_2d = Point()
        p1_2d.x = dp.x
        p1_2d.y = dp.y
        p1_2d.z = 0.10

        rope_marker.points = [p0_2d, p1_2d]
        markers.markers.append(rope_marker)

        # ============================================================
        # 3: 期望狗位置 (紫色球)
        # ============================================================
        desired_marker = Marker()
        desired_marker.header = header
        desired_marker.ns = 'guidance_geometry'
        desired_marker.id = 3
        desired_marker.type = Marker.SPHERE
        desired_marker.action = Marker.ADD
        desired_marker.pose.position.x = desired_dog_x
        desired_marker.pose.position.y = desired_dog_y
        desired_marker.pose.position.z = 0.10
        desired_marker.pose.orientation.w = 1.0
        desired_marker.scale.x = 0.15
        desired_marker.scale.y = 0.15
        desired_marker.scale.z = 0.15
        desired_marker.color.r = 1.0
        desired_marker.color.g = 0.0
        desired_marker.color.b = 1.0
        desired_marker.color.a = 0.90
        markers.markers.append(desired_marker)

        # ============================================================
        # 4: 状态文字 (显示 Lxy, L3D, eLxy)
        # ============================================================
        text_marker = Marker()
        text_marker.header = header
        text_marker.ns = 'guidance_geometry'
        text_marker.id = 4
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.x = 0.5 * (hp.x + dp.x)
        text_marker.pose.position.y = 0.5 * (hp.y + dp.y)
        text_marker.pose.position.z = 0.35
        text_marker.pose.orientation.w = 1.0
        text_marker.scale.z = 0.16

        if abs(leash_error) <= self.taut_tolerance:
            state_text = 'S-compatible'
            text_marker.color.r = 0.10
            text_marker.color.g = 1.00
            text_marker.color.b = 0.10
        else:
            state_text = 'outside S'
            text_marker.color.r = 1.00
            text_marker.color.g = 0.20
            text_marker.color.b = 0.10

        text_marker.color.a = 1.0
        text_marker.text = (
            f'Lxy={distance:.2f} m  '
            f'L3D={distance_3d:.2f} m  '
            f'eLxy={leash_error:+.2f} m  '
            f'{state_text}'
        )
        markers.markers.append(text_marker)

        # ============================================================
        # 5: 紫色三维实体绳 (显示真实连接)
        # ============================================================
        rope_3d_marker = Marker()
        rope_3d_marker.header = header
        rope_3d_marker.ns = 'guidance_geometry'
        rope_3d_marker.id = 5
        rope_3d_marker.type = Marker.LINE_STRIP
        rope_3d_marker.action = Marker.ADD
        rope_3d_marker.pose.orientation.w = 1.0
        rope_3d_marker.scale.x = 0.025
        rope_3d_marker.color.r = 1.0
        rope_3d_marker.color.g = 0.2
        rope_3d_marker.color.b = 1.0
        rope_3d_marker.color.a = 1.0

        # 人的三维连接点 (躯干中心)
        p3d_h = Point()
        p3d_h.x = hp.x
        p3d_h.y = hp.y
        p3d_h.z = self.human_attachment_height

        # 狗的三维连接点 (背部上方)
        p3d_d = Point()
        p3d_d.x = dp.x
        p3d_d.y = dp.y
        p3d_d.z = self.dog_attachment_height

        rope_3d_marker.points = [p3d_h, p3d_d]
        markers.markers.append(rope_3d_marker)

        # --- 发布 ---
        self.marker_pub.publish(markers)


def main(args=None):

    rclpy.init(args=args)

    node = GuidanceGeometryMarkers()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
