#!/usr/bin/env python3

import math
import os

import rclpy

from rclpy.node import Node

from ament_index_python.packages import (
    get_package_share_directory
)

from nav_msgs.msg import Odometry

from gazebo_msgs.srv import (
    GetEntityState,
    SetEntityState,
    SpawnEntity,
)


# ============================================================
# 新的四元数工具函数：将Z轴旋转到目标向量方向
# ============================================================
def quaternion_from_z_axis_to_vector(
    vx,
    vy,
    vz
):
    """
    计算一个四元数，将局部坐标系的Z轴 (0,0,1) 旋转到
    与给定向量 (vx, vy, vz) 相同的方向。
    """
    norm = math.sqrt(
        vx * vx +
        vy * vy +
        vz * vz
    )

    if norm < 1e-9:
        # 零向量，返回单位四元数
        return 0.0, 0.0, 0.0, 1.0

    # 单位向量
    ux = vx / norm
    uy = vy / norm
    uz = vz / norm

    # Z轴 (0,0,1) 与目标向量 u 的点积
    dot = uz

    # 如果目标向量与Z轴方向完全相反 (180度)
    if dot < -0.999999:
        # 绕X轴旋转180度
        return 1.0, 0.0, 0.0, 0.0

    # 旋转轴: Z轴 叉乘 目标向量 u
    cx = -uy
    cy = ux
    cz = 0.0

    # 半角余弦
    qw = math.sqrt(
        (1.0 + dot) * 0.5
    )

    # 半角正弦与旋转轴的乘积
    # 使用公式: q_xyz = (u x Z) * (1 / (2 * qw))
    scale = (
        0.5 / qw
        if qw > 1e-9
        else 0.0
    )

    qx = cx * scale
    qy = cy * scale
    qz = cz * scale

    return qx, qy, qz, qw


# ============================================================
# LeashVisualizer 主类
# ============================================================
class LeashVisualizer(Node):

    def __init__(self):

        super().__init__(
            'leash_visualizer'
        )

        # --- 参数声明 ---
        self.declare_parameter(
            'dog_entity',
            'go2'
        )

        self.declare_parameter(
            'leash_entity',
            'guidance_leash'
        )

        self.declare_parameter(
            'leash_length',  # 仅用于调试信息，视觉长度由SDF定义
            1.20
        )

        self.declare_parameter(
            'human_attachment_height',
            0.65
        )

        self.declare_parameter(
            'dog_attachment_z_offset',
            0.10
        )

        self.declare_parameter(
            'update_rate',
            15.0
        )

        # --- 读取参数 ---
        self.dog_entity = str(
            self.get_parameter(
                'dog_entity'
            ).value
        )

        self.leash_entity = str(
            self.get_parameter(
                'leash_entity'
            ).value
        )

        self.leash_length = float(
            self.get_parameter(
                'leash_length'
            ).value
        )

        self.human_attachment_height = float(
            self.get_parameter(
                'human_attachment_height'
            ).value
        )

        self.dog_attachment_z_offset = float(
            self.get_parameter(
                'dog_attachment_z_offset'
            ).value
        )

        update_rate = float(
            self.get_parameter(
                'update_rate'
            ).value
        )

        # --- 订阅与客户端 ---
        self.human_raw = None

        self.human_sub = (
            self.create_subscription(
                Odometry,
                '/human/odom_raw',
                self.human_callback,
                20
            )
        )

        self.get_state_client = (
            self.create_client(
                GetEntityState,
                '/get_entity_state'
            )
        )

        self.set_state_client = (
            self.create_client(
                SetEntityState,
                '/set_entity_state'
            )
        )

        self.spawn_client = (
            self.create_client(
                SpawnEntity,
                '/spawn_entity'
            )
        )

        self.pending_dog_request = False

        self.timer = self.create_timer(
            1.0 / max(update_rate, 1.0),
            self.update
        )

        self.get_logger().info(
            'Gazebo leash visualizer ready (3D mode)'
        )


    def human_callback(
        self,
        msg
    ):
        self.human_raw = msg


    def wait_for_services(self):

        for client, name in [
            (
                self.get_state_client,
                '/get_entity_state'
            ),
            (
                self.set_state_client,
                '/set_entity_state'
            ),
            (
                self.spawn_client,
                '/spawn_entity'
            ),
        ]:

            while rclpy.ok():

                if client.wait_for_service(
                    timeout_sec=1.0
                ):
                    break

                self.get_logger().info(
                    f'Waiting for {name} ...'
                )


    def entity_exists(
        self,
        name
    ):

        request = (
            GetEntityState.Request()
        )

        request.name = name
        request.reference_frame = 'world'

        future = (
            self.get_state_client.
            call_async(request)
        )

        rclpy.spin_until_future_complete(
            self,
            future
        )

        response = future.result()

        return (
            response is not None and
            response.success
        )


    def spawn_leash(self):

        self.wait_for_services()

        if self.entity_exists(
            self.leash_entity
        ):

            self.get_logger().info(
                'Leash entity already exists'
            )

            return True


        package_share = (
            get_package_share_directory(
                'hybrid_guidance_sim'
            )
        )

        sdf_path = os.path.join(
            package_share,
            'models',
            'leash',
            'model.sdf'
        )


        with open(
            sdf_path,
            'r',
            encoding='utf-8'
        ) as file:

            model_xml = file.read()


        request = SpawnEntity.Request()

        request.name = (
            self.leash_entity
        )

        request.xml = model_xml

        request.reference_frame = (
            'world'
        )

        # 初始位置无关紧要，第一帧更新会修正
        request.initial_pose.position.z = 0.0
        request.initial_pose.orientation.w = 1.0


        future = (
            self.spawn_client.
            call_async(request)
        )

        rclpy.spin_until_future_complete(
            self,
            future
        )

        response = future.result()

        if (
            response is None or
            not response.success
        ):

            self.get_logger().error(
                'Failed to spawn leash'
            )

            return False


        self.get_logger().info(
            'Gazebo leash spawned'
        )

        return True


    def update(self):

        if self.human_raw is None:
            return

        if self.pending_dog_request:
            return

        if not (
            self.get_state_client.
            service_is_ready()
        ):
            return


        request = (
            GetEntityState.Request()
        )

        request.name = (
            self.dog_entity
        )

        request.reference_frame = (
            'world'
        )

        self.pending_dog_request = True

        future = (
            self.get_state_client.
            call_async(request)
        )

        future.add_done_callback(
            self.dog_state_callback
        )


    def dog_state_callback(
        self,
        future
    ):

        self.pending_dog_request = False

        try:
            response = future.result()

        except Exception as exc:

            self.get_logger().warning(
                f'get dog state failed: {exc}'
            )

            return


        if not response.success:
            return


        # --- 获取原始位置 ---
        # 人的模型原点 (z=0)
        hp = (
            self.human_raw.
            pose.pose.position
        )

        # 狗的模型原点 (z≈0.215)
        dp = (
            response.state.pose.position
        )

        # --- 定义三维连接点 ---
        # 人：躯干中心
        hx = hp.x
        hy = hp.y
        hz = hp.z + self.human_attachment_height

        # 狗：背部上方
        dx = dp.x
        dy = dp.y
        dz = dp.z + self.dog_attachment_z_offset

        # --- 计算从人到狗的三维向量 ---
        vx = dx - hx
        vy = dy - hy
        vz = dz - hz

        # 计算三维距离，用于调试
        distance_3d = math.sqrt(
            vx * vx +
            vy * vy +
            vz * vz
        )

        if distance_3d < 1e-6:
            return

        # --- 计算圆柱体的中点 (三维) ---
        mid_x = 0.5 * (hx + dx)
        mid_y = 0.5 * (hy + dy)
        mid_z = 0.5 * (hz + dz)

        # --- 计算将Z轴指向向量的四元数 ---
        qx, qy, qz, qw = (
            quaternion_from_z_axis_to_vector(
                vx,
                vy,
                vz
            )
        )

        # --- 构建并发送 SetEntityState 请求 ---
        request = (
            SetEntityState.Request()
        )

        request.state.name = (
            self.leash_entity
        )

        request.state.reference_frame = (
            'world'
        )

        request.state.pose.position.x = mid_x
        request.state.pose.position.y = mid_y
        request.state.pose.position.z = mid_z

        request.state.pose.orientation.x = qx
        request.state.pose.orientation.y = qy
        request.state.pose.orientation.z = qz
        request.state.pose.orientation.w = qw

        # 可选：发布速度为零，避免意外运动
        request.state.twist.linear.x = 0.0
        request.state.twist.linear.y = 0.0
        request.state.twist.linear.z = 0.0
        request.state.twist.angular.x = 0.0
        request.state.twist.angular.y = 0.0
        request.state.twist.angular.z = 0.0

        self.set_state_client.call_async(
            request
        )

        # 可选：打印调试信息 (频率限制)
        # self.get_logger().info(
        #     f'3D leash: L={distance_3d:.3f}, '
        #     f'Lxy={math.hypot(vx, vy):.3f}'
        # )


def main(args=None):

    rclpy.init(args=args)

    node = LeashVisualizer()

    if node.spawn_leash():

        try:
            rclpy.spin(node)

        except KeyboardInterrupt:
            pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
