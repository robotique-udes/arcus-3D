import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG_DIR = os.path.join(get_package_share_directory("pure_pursuit"), "config")


def load(name):
    with open(os.path.join(CONFIG_DIR, name)) as f:
        return yaml.safe_load(f)["/arcus/pure_pursuit"]["ros__parameters"]


def launch_setup(context):
    params = load("pure_pursuit_params.yaml")
    if LaunchConfiguration("sim").perform(context).lower() == "true":
        params.update(load("pure_pursuit_sim.yaml"))
    for name in ("waypoints_file_path", "waypoints_frame"):
        value = LaunchConfiguration(name).perform(context)
        if value:
            params[name] = value

    return [
        Node(
            package="pure_pursuit",
            executable="pure_pursuit",
            namespace="arcus",
            name="pure_pursuit",
            parameters=[params],
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("sim", default_value="false"),
            DeclareLaunchArgument("waypoints_file_path", default_value=""),
            DeclareLaunchArgument("waypoints_frame", default_value=""),
            OpaqueFunction(function=launch_setup),
        ]
    )
