"""Localization of the Arcus 3D car, the same on the real car and in the sim.

  EKF (robot_localization)  wheel odom + car IMU + ZED orientation  ->  odom -> base_link, /odometry/filtered
  RTAB-Map (ZED RGB-D)      /odometry/filtered + RGB-D + ZED IMU    ->  map -> odom, /rtabmap/*

Frame ownership, which both stacks must respect:
  map -> odom          RTAB-Map (ZED wrapper / sim bridge: pos_tracking.publish_map_tf false)
  odom -> base_link    this EKF (ZED: publish_tf false; vesc_to_odom / sim bridge: TF off)
  base_link -> ...     robot_state_publisher with arcus_description

Included by arcus_onboard_bringup (car) and roboracer_bridge's rtabmap_sim.launch.py (sim).

  ros2 launch arcus_localization localization.launch.py
  ros2 launch arcus_localization localization.launch.py localization:=true   # reuse the saved map
  ros2 launch arcus_localization localization.launch.py slam:=false          # EKF only
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ("true", "1", "yes")


def _launch_setup(context, *_args, **_kwargs):
    share = get_package_share_directory("arcus_localization")
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    use_sim_time = _truthy(context, "use_sim_time")
    zed_arg = arg("zed_prefix").strip().rstrip("/")
    zed = zed_arg or "/zed/zed_node"

    # Topics are in config/ekf.yaml; a launch argument replaces one only when it is given.
    ekf_overrides = {"use_sim_time": use_sim_time}
    if arg("wheel_odom_topic").strip():
        ekf_overrides["odom0"] = arg("wheel_odom_topic").strip()
    if zed_arg:
        ekf_overrides["odom1"] = f"{zed_arg}/odom"
    if arg("imu_topic").strip():
        ekf_overrides["imu0"] = arg("imu_topic").strip()

    ekf_params = arg("ekf_params_file").strip() or os.path.join(share, "config", "ekf.yaml")
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[os.path.abspath(os.path.expanduser(ekf_params)), ekf_overrides],
    )
    actions = [ekf]

    if _truthy(context, "slam"):
        localization = _truthy(context, "localization")
        rtabmap_params = arg("rtabmap_params_file").strip() or os.path.join(
            share, "config", "rtabmap.yaml"
        )
        parameters = [
            os.path.abspath(os.path.expanduser(rtabmap_params)),
            {
                # Set here because they follow launch arguments; everything else is in the YAML.
                "use_sim_time": use_sim_time,
                "database_path": os.path.abspath(os.path.expanduser(arg("database_path"))),
                "Mem/IncrementalMemory": "false" if localization else "true",
                "Mem/InitWMWithAllNodes": "true" if localization else "false",
            },
        ]
        remappings = [
            ("rgb/image", f"{zed}/rgb/color/rect/image"),
            ("rgb/camera_info", f"{zed}/rgb/color/rect/camera_info"),
            ("depth/image", f"{zed}/depth/depth_registered"),
            ("odom", "/odometry/filtered"),
            ("imu", f"{zed}/imu/data"),
        ]
        actions.append(
            Node(
                package="rtabmap_slam",
                executable="rtabmap",
                name="rtabmap",
                namespace="rtabmap",
                output="screen",
                parameters=parameters,
                remappings=remappings,
                # A new map every run unless localizing in the saved one.
                arguments=[] if localization else ["-d"],
            )
        )
        if _truthy(context, "rtabmap_viz"):
            actions.append(
                Node(
                    package="rtabmap_viz",
                    executable="rtabmap_viz",
                    name="rtabmap_viz",
                    namespace="rtabmap",
                    output="log",
                    parameters=parameters,
                    remappings=remappings,
                )
            )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "slam", default_value="true", description="Run RTAB-Map (false: EKF only, no map frame)"
            ),
            DeclareLaunchArgument(
                "localization",
                default_value="false",
                description="Localize in the map at database_path instead of building a new one",
            ),
            DeclareLaunchArgument(
                "database_path",
                default_value="~/.ros/rtabmap.db",
                description="RTAB-Map database (overwritten each mapping run)",
            ),
            DeclareLaunchArgument(
                "wheel_odom_topic", default_value="", description="EKF odom0 (empty = ekf.yaml: /odom)"
            ),
            DeclareLaunchArgument(
                "imu_topic", default_value="", description="EKF imu0, car IMU (empty = ekf.yaml: /imu/data)"
            ),
            DeclareLaunchArgument(
                "zed_prefix",
                default_value="",
                description="ZED wrapper topic namespace for the EKF and RTAB-Map (empty = /zed/zed_node)",
            ),
            DeclareLaunchArgument("ekf_params_file", default_value="", description="Empty = config/ekf.yaml"),
            DeclareLaunchArgument(
                "rtabmap_params_file", default_value="", description="Empty = config/rtabmap.yaml"
            ),
            DeclareLaunchArgument("rtabmap_viz", default_value="false", description="Open rtabmap_viz"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
