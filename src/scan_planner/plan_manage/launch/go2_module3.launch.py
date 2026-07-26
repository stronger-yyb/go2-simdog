import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition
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

    # CMake 会把 launch/default.rviz 安装到：
    # share/scan_planner/rviz/default.rviz
    planner_rviz_config = os.path.join(
        scan_share,
        "rviz",
        "default.rviz",
    )

    # ------------------------------------------------------------------
    # 1. Go2 Gazebo + CHAMP + ros2_control + Velodyne
    # ------------------------------------------------------------------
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

            # 重要：
            # 禁止子 launch 启动 CHAMP 自带 RViz。
            # RViz 在本文件中单独启动。
            "rviz": "false",

            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    # ------------------------------------------------------------------
    # 2. 单独启动 SCAN-Planner RViz
    # ------------------------------------------------------------------
    planner_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(
            LaunchConfiguration("rviz")
        ),
        arguments=[
            "-d",
            planner_rviz_config,
        ],
        parameters=[
            {
                # 重要：防止 RViz 使用墙钟时间。
                "use_sim_time": True,
            }
        ],
    )

    # ------------------------------------------------------------------
    # 3. Ground-truth 状态适配器
    # ------------------------------------------------------------------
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

    # ------------------------------------------------------------------
    # 4. 发布 world -> base_footprint
    #
    # 已有 TF：
    #   base_footprint -> base_link
    #
    # 新增后形成：
    #   world -> base_footprint -> base_link -> velodyne / legs / ...
    # ------------------------------------------------------------------
    ground_truth_tf = Node(
        package="go2_state_adapter",
        executable="ground_truth_tf_node",
        name="ground_truth_tf_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,

                "input_odom_topic": "/odom/ground_truth",
                "parent_frame": "world",
                "child_frame": "base_link",
            }
        ],
    )

    # ------------------------------------------------------------------
    # 5. Velodyne 点云适配器
    # ------------------------------------------------------------------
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

    # ------------------------------------------------------------------
    # 6. SCAN 规划节点
    # ------------------------------------------------------------------
    planner = Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        output="screen",
        parameters=[
            planner_yaml,
            {
                "use_sim_time": True,

                # RViz 2D Goal Pose 模式。
                "fsm.navi_mode": 1,

                "grid_map.frame_id": "world",
                "grid_map.sensor_type": "lidar",

                # /planning/cloud 中的点仍属于 velodyne 坐标系。
                "grid_map.cloud_is_world": False,

                # /planning/sensor_odom 已经表示 T_world_velodyne。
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

    # ------------------------------------------------------------------
    # 7. 闭环控制器
    # ------------------------------------------------------------------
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

    return LaunchDescription([
        # --------------------------------------------------------------
        # Launch 参数
        # --------------------------------------------------------------
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Launch SCAN-Planner RViz",
        ),

        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Launch Gazebo GUI",
        ),

        # --------------------------------------------------------------
        # NVIDIA OpenGL
        # --------------------------------------------------------------
        UnsetEnvironmentVariable(
            name="LIBGL_ALWAYS_SOFTWARE"
        ),

        SetEnvironmentVariable(
            name="__NV_PRIME_RENDER_OFFLOAD",
            value="1",
        ),

        SetEnvironmentVariable(
            name="__GLX_VENDOR_LIBRARY_NAME",
            value="nvidia",
        ),

        SetEnvironmentVariable(
            name="__VK_LAYER_NV_optimus",
            value="NVIDIA_only",
        ),

        # --------------------------------------------------------------
        # 启动顺序
        # --------------------------------------------------------------
        gazebo,
        planner_rviz,

        state_adapter,
        ground_truth_tf,
        cloud_adapter,

        planner,
        closed_loop_controller,
    ])
