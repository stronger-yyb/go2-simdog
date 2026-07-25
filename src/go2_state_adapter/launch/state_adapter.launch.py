from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("go2_state_adapter")

    parameter_file = os.path.join(
        package_share,
        "config",
        "state_adapter.yaml",
    )

    return LaunchDescription(
        [
            Node(
                package="go2_state_adapter",
                executable="state_adapter_node",
                name="go2_state_adapter",
                output="screen",
                parameters=[parameter_file],
            )
        ]
    )