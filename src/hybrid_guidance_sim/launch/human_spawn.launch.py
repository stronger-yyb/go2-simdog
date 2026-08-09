from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    spawn_human = Node(
        package='hybrid_guidance_sim',
        executable='spawn_human_relative.py',
        parameters=[
            {
                'use_sim_time': True,
                'dog_entity': 'go2',
                'human_entity': 'human',
                'leash_length': 1.20,  # Lxy: 水平牵引距离
            }
        ],
        output='screen'
    )

    human_state_adapter = Node(
        package='hybrid_guidance_sim',
        executable='human_state_adapter.py',
        parameters=[
            {
                'use_sim_time': True,
                'dog_entity': 'go2',
                'odom_frame': 'odom',
                'human_frame': 'human_base',
            }
        ],
        output='screen'
    )

    leash_visualizer = Node(
        package='hybrid_guidance_sim',
        executable='leash_visualizer.py',
        parameters=[
            {
                'use_sim_time': True,
                'dog_entity': 'go2',
                'leash_entity': 'guidance_leash',
                # Lxy: 水平投影长度，用于调试信息
                'leash_length': 1.20,
                # 三维连接点高度参数
                'human_attachment_height': 0.85,   # 人体躯干中心高度
                'dog_attachment_z_offset': 0.10,   # 狗背部相对于其模型原点的高度
                'update_rate': 15.0,
            }
        ],
        output='screen'
    )

    geometry_markers = Node(
        package='hybrid_guidance_sim',
        executable='guidance_geometry_markers.py',
        parameters=[
            {
                'use_sim_time': True,
                'human_radius': 0.48,
                'dog_radius': 0.50,
                'leash_length': 1.20,  # Lxy: 用于RViz中投影绳段的显示
                'taut_tolerance': 0.20,
                # 三维连接点高度参数 (与leash_visualizer保持一致)
                'human_attachment_height': 0.85,
                'dog_attachment_height': 0.315,   # 注意: 这里是绝对高度，不是偏移量
            }
        ],
        output='screen'
    )

    return LaunchDescription([
        spawn_human,
        human_state_adapter,
        leash_visualizer,
        geometry_markers,
    ])
