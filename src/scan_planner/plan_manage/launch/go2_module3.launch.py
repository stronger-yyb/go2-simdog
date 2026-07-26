import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    scan_share = get_package_share_directory("scan_planner")
    go2_config_share = get_package_share_directory("go2_config")

    planner_yaml = os.path.join(
        scan_share,
        "config",
        "planner.yaml",
    )

    controllers_yaml = os.path.join(
        scan_share,
        "config",
        "controllers.yaml",
    )
    
    # 1. Go2 Gazebo + CHAMP + ros2_control + Velodyne
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                go2_config_share,
                "launch",
                "gazebo_velodyne.launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": "true",
            "rviz": LaunchConfiguration("rviz"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    # 2. Ground-truth 状态适配器
    state_adapter = Node(
        package="go2_state_adapter",
        executable="state_adapter_node",
        name="go2_state_adapter",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,

                "input_odom_topic": "/odom/ground_truth",
                "body_odom_topic": "/planning/body_odom",
                "sensor_odom_topic": "/planning/sensor_odom",

                "expected_fixed_frame": "world",
                "body_frame": "base_link",
                "sensor_frame": "velodyne",

                "tf_timeout": 0.2,
                "publish_sensor_twist": False,
            }
        ],
    )

    # 3. Velodyne 点云适配器
    cloud_adapter = Node(
        package="go2_cloud_adapter",
        executable="cloud_adapter_node",
        name="go2_cloud_adapter",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,

                "input_topic": "/velodyne_points",
                "output_topic": "/planning/cloud",
                "expected_frame": "velodyne",

                "min_range": 0.30,
                "max_range": 8.00,
                "voxel_leaf_size": 0.05,

                "enable_self_filter": True,
                "self_min_x": -0.65,
                "self_max_x": 0.20,
                "self_min_y": -0.35,
                "self_max_y": 0.35,
                "self_min_z": -0.65,
                "self_max_z": 0.10,
            }
        ],
    )

    # 4. SCAN 规划节点
    #
    # 注意：这里没有 remappings。
    # 因为你已经在 SCAN 源码中直接订阅 /planning/...。
    planner = Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        output="screen",
        parameters=[
            planner_yaml,
            {
                "use_sim_time": True,
                "fsm.navi_mode": 1,

                "grid_map.frame_id": "world",
                "grid_map.sensor_type": "lidar",

                # /planning/cloud 里的点属于 velodyne。
                "grid_map.cloud_is_world": False,

                # /planning/sensor_odom 已经是 T_world_velodyne。
                "grid_map.need_extrinsic": False,

                # 首轮测试限制速度。
                "manager.max_vel": 0.25,
                "manager.max_acc": 0.25,
                "manager.max_jerk": 2.0,

                "optimization.max_vel": 0.25,
                "optimization.max_acc": 0.25,
            },
        ],
    )
    closed_loop_controller = Node(
        package="scan_planner",
        executable="closed_loop_controller",
        name="closed_loop_controller",
        output="screen",
        parameters=[
            controllers_yaml,
            {
                "use_sim_time": True,
            },
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
            ),
            gazebo,
            state_adapter,
            cloud_adapter,
            planner,
            closed_loop_controller,
        ]
    )
