import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory("arcus_master"), "config", "master_node.yaml")
    deadman_required = LaunchConfiguration("deadman_required")

    node = Node(
        package="arcus_master",
        executable="master_node",
        namespace="arcus",
        name="master_node",
        parameters=[params, {"deadman_required": ParameterValue(deadman_required, value_type=bool)}],
        output="screen",
    )

    return LaunchDescription([DeclareLaunchArgument("deadman_required", default_value="true"), node])
