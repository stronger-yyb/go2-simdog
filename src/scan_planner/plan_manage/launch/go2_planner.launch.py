import os

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    scan_share = get_package_share_directory(
        "scan_planner"
    )

    planner_yaml = os.path.join(
        scan_share,
        "config",
        "planner.yaml",
    )

    planner = Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        output="screen",
        parameters=[planner_yaml],
    )

    return LaunchDescription([planner])
