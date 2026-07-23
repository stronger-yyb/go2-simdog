import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 避免继承软件渲染设置。
    # 只影响当前 ros2 launch 进程及其子进程，不修改父终端。
    os.environ.pop("LIBGL_ALWAYS_SOFTWARE", None)

    config_pkg_share = get_package_share_directory("go2_config")
    descr_pkg_share = get_package_share_directory("go2_description")

    joints_config = os.path.join(
        config_pkg_share,
        "config",
        "joints",
        "joints.yaml",
    )

    # 注意：路径组件开头不能写 "/"。
    # os.path.join(prefix, "/config/...") 会直接丢弃 prefix。
    ros_control_config = os.path.join(
        config_pkg_share,
        "config",
        "ros_control",
        "ros_control.yaml",
    )

    gait_config = os.path.join(
        config_pkg_share,
        "config",
        "gait",
        "gait.yaml",
    )

    links_config = os.path.join(
        config_pkg_share,
        "config",
        "links",
        "links.yaml",
    )

    default_model_path = os.path.join(
        descr_pkg_share,
        "xacro",
        "robot_VLP.xacro",
    )

    default_world_path = os.path.join(
        config_pkg_share,
        "worlds",
        "my.world",
    )

    # ---------------- Launch arguments ----------------

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use Gazebo simulation clock",
    )

    # 默认同时启动 RViz。
    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Launch RViz2",
    )

    declare_robot_name = DeclareLaunchArgument(
        "robot_name",
        default_value="go2",
        description="Robot name",
    )

    declare_lite = DeclareLaunchArgument(
        "lite",
        default_value="false",
        description="Use CHAMP lite mode",
    )

    declare_ros_control_file = DeclareLaunchArgument(
        "ros_control_file",
        default_value=ros_control_config,
        description="ROS control configuration path",
    )

    declare_gazebo_world = DeclareLaunchArgument(
        "world",
        default_value=default_world_path,
        description="Gazebo world file",
    )

    declare_gui = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch Gazebo client GUI",
    )

    declare_world_init_x = DeclareLaunchArgument(
        "world_init_x",
        default_value="3.0",
    )

    declare_world_init_y = DeclareLaunchArgument(
        "world_init_y",
        default_value="0.0",
    )

    declare_world_init_z = DeclareLaunchArgument(
        "world_init_z",
        default_value="0.275",
    )

    declare_world_init_heading = DeclareLaunchArgument(
        "world_init_heading",
        default_value="0.0",
    )

    # ---------------- NVIDIA GPU ----------------
    #
    # Gazebo Classic 和 RViz2 主要使用 OpenGL/GLX。
    # 这些变量使图形进程通过 NVIDIA PRIME Render Offload
    # 使用独立显卡渲染。
    nvidia_prime_offload = [
        SetEnvironmentVariable(
            name="__NV_PRIME_RENDER_OFFLOAD",
            value="1",
        ),
        SetEnvironmentVariable(
            name="__GLX_VENDOR_LIBRARY_NAME",
            value="nvidia",
        ),
        # 主要作用于可能使用 Vulkan 的子进程。
        SetEnvironmentVariable(
            name="__VK_LAYER_NV_optimus",
            value="NVIDIA_only",
        ),
    ]

    # ---------------- CHAMP bringup ----------------

    bringup_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("champ_bringup"),
                "launch",
                "bringup.launch.py",
            )
        ),
        launch_arguments={
            "description_path": default_model_path,
            "joints_map_path": joints_config,
            "links_map_path": links_config,
            "gait_config_path": gait_config,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "robot_name": LaunchConfiguration("robot_name"),
            "gazebo": "true",
            "lite": LaunchConfiguration("lite"),
            "rviz": LaunchConfiguration("rviz"),
            "joint_controller_topic":
                "joint_group_effort_controller/joint_trajectory",
            "hardware_connected": "false",
            "publish_foot_contacts": "false",
            "close_loop_odom": "true",
        }.items(),
    )

    # ---------------- Gazebo ----------------

    gazebo_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("champ_gazebo"),
                "launch",
                "gazebo.launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "robot_name": LaunchConfiguration("robot_name"),
            "world": LaunchConfiguration("world"),
            "lite": LaunchConfiguration("lite"),
            "world_init_x": LaunchConfiguration("world_init_x"),
            "world_init_y": LaunchConfiguration("world_init_y"),
            "world_init_z": LaunchConfiguration("world_init_z"),
            "world_init_heading":
                LaunchConfiguration("world_init_heading"),
            "gui": LaunchConfiguration("gui"),
            "close_loop_odom": "true",
        }.items(),
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            declare_rviz,
            declare_robot_name,
            declare_lite,
            declare_ros_control_file,
            declare_gazebo_world,
            declare_gui,
            declare_world_init_x,
            declare_world_init_y,
            declare_world_init_z,
            declare_world_init_heading,

            # 必须放在 Gazebo、RViz 的 IncludeLaunchDescription 之前。
            *nvidia_prime_offload,

            bringup_ld,
            gazebo_ld,
        ]
    )
