#!/usr/bin/env python3

import os
import math  # <--- 新增，用于数学计算

import rclpy

from rclpy.node import Node

from ament_index_python.packages import (
    get_package_share_directory
)

from gazebo_msgs.srv import (
    GetEntityState,
    SpawnEntity,
)


class HumanSpawner(Node):

    def __init__(self):

        super().__init__(
            'spawn_human_relative'
        )

        self.declare_parameter(
            'dog_entity',
            'go2'
        )

        self.declare_parameter(
            'human_entity',
            'human'
        )

        self.declare_parameter(
            'leash_length',
            1.20
        )

        self.dog_entity = str(
            self.get_parameter(
                'dog_entity'
            ).value
        )

        self.human_entity = str(
            self.get_parameter(
                'human_entity'
            ).value
        )

        self.leash_length = float(
            self.get_parameter(
                'leash_length'
            ).value
        )


        self.get_state_client = (
            self.create_client(
                GetEntityState,
                '/get_entity_state'
            )
        )

        self.spawn_client = (
            self.create_client(
                SpawnEntity,
                '/spawn_entity'
            )
        )


    def wait_for_dog(self):
        """
        等待 Gazebo 中的机器狗实体出现，并返回其完整状态。
        """
        self.get_logger().info(
            'Waiting for Go2 entity...'
        )

        while rclpy.ok():

            if not (
                self.get_state_client.
                wait_for_service(
                    timeout_sec=1.0
                )
            ):
                continue


            request = (
                GetEntityState.Request()
            )

            request.name = (
                self.dog_entity
            )

            request.reference_frame = (
                'world'
            )


            future = (
                self.get_state_client.
                call_async(request)
            )

            rclpy.spin_until_future_complete(
                self,
                future
            )


            # 修改点: 成功时返回 state 对象
            if (
                future.result() is not None and
                future.result().success
            ):

                self.get_logger().info(
                    f'Found Gazebo entity '
                    f'{self.dog_entity}'
                )

                return future.result().state


            self.get_logger().info(
                'Go2 not spawned yet; retrying...'
            )

        # 修改点: 失败时返回 None
        return None


    def spawn(self):

        # 修改点: 获取狗的完整状态
        dog_state = self.wait_for_dog()
        
        if dog_state is None:
            self.get_logger().error(
                'Could not get dog state. Aborting spawn.'
            )
            return False


        if not (
            self.spawn_client.
            wait_for_service(
                timeout_sec=10.0
            )
        ):

            self.get_logger().error(
                '/spawn_entity unavailable'
            )

            return False


        package_share = (
            get_package_share_directory(
                'hybrid_guidance_sim'
            )
        )


        sdf_path = os.path.join(
            package_share,
            'models',
            'human',
            'model.sdf'
        )


        with open(
            sdf_path,
            'r',
            encoding='utf-8'
        ) as file:

            model_xml = file.read()


        # --- 修改开始: 计算人在 world 坐标系下的位姿 ---

        # 1. 获取狗的位姿和朝向
        dog_x = dog_state.pose.position.x
        dog_y = dog_state.pose.position.y
        
        q = dog_state.pose.orientation
        # 将四元数转换为偏航角 (yaw)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        dog_yaw = math.atan2(siny_cosp, cosy_cosp)

        # 2. 计算人在世界坐标系中的位置 (狗正后方 1.2 米，且 z=0)
        human_x = dog_x - self.leash_length * math.cos(dog_yaw)
        human_y = dog_y - self.leash_length * math.sin(dog_yaw)
        human_z = 0.0  # 强制放在地面

        # 3. 人的初始朝向与狗一致
        human_yaw = dog_yaw

        # --- 修改结束 ---

        request = SpawnEntity.Request()

        request.name = (
            self.human_entity
        )

        request.xml = model_xml

        request.robot_namespace = (
            '/human'
        )

        # 修改点: 参考系改为 'world'
        request.reference_frame = 'world'

        # 修改点: 使用计算出的世界坐标
        request.initial_pose.position.x = human_x
        request.initial_pose.position.y = human_y
        request.initial_pose.position.z = human_z

        # 人的初始朝向与狗一致 (通过偏航角设置四元数)
        request.initial_pose.orientation.x = 0.0
        request.initial_pose.orientation.y = 0.0
        request.initial_pose.orientation.z = math.sin(0.5 * human_yaw)
        request.initial_pose.orientation.w = math.cos(0.5 * human_yaw)


        self.get_logger().info(
            f'Spawning human at world '
            f'({human_x:.3f}, {human_y:.3f}, {human_z:.3f}), '
            f'{self.leash_length:.2f} m '
            f'behind {self.dog_entity}'
        )


        future = (
            self.spawn_client.call_async(
                request
            )
        )

        rclpy.spin_until_future_complete(
            self,
            future
        )


        response = future.result()


        if response is None:

            self.get_logger().error(
                'Spawn service failed'
            )

            return False


        if not response.success:

            self.get_logger().error(
                response.status_message
            )

            return False


        self.get_logger().info(
            'Human spawned successfully'
        )

        return True


def main(args=None):

    rclpy.init(args=args)

    node = HumanSpawner()

    node.spawn()

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
