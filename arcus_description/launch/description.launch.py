import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(
        get_package_share_directory("arcus_description"), "urdf", "arcus.urdf.xacro"
    )
    robot_description = ParameterValue(
        Command(
            [
                "xacro ", xacro_file,
                " external_imu:=", LaunchConfiguration("external_imu"),
                " external_imu_xyz:='", LaunchConfiguration("external_imu_xyz"), "'",
                " external_imu_rpy:='", LaunchConfiguration("external_imu_rpy"), "'",
            ]
        ),
        value_type=str,
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "ignore_timestamp",
                default_value="false",
                description="Publish the joint TFs on every /joint_states message instead of "
                "throttling them to 20 Hz (the sim passes true, or RViz draws the wheels from an "
                "older base_link pose and they trail the car)",
            ),
            DeclareLaunchArgument(
                "external_imu", default_value="false", description="Add ext_imu_link (external IMU)"
            ),
            DeclareLaunchArgument(
                "external_imu_xyz", default_value="0 0 0.05", description="ext_imu_link in base_link (m)"
            ),
            DeclareLaunchArgument(
                "external_imu_rpy", default_value="0 0 0", description="ext_imu_link in base_link (rad)"
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="log",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "ignore_timestamp": ParameterValue(
                            LaunchConfiguration("ignore_timestamp"), value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
