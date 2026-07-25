import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory(
        "go2_cloud_adapter"
    )

    parameter_file = os.path.join(
        package_share,
        "config",
        "cloud_adapter.yaml",
    )

    return LaunchDescription(
        [
            Node(
                package="go2_cloud_adapter",
                executable="cloud_adapter_node",
                name="go2_cloud_adapter",
                output="screen",
                parameters=[parameter_file],
            )
        ]
    )
