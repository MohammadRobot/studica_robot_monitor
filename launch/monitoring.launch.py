"""Launch standard robot diagnostics and aggregation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("studica_robot_monitor")
    monitor_config = os.path.join(package_share, "config", "monitor.yaml")
    aggregator_config = os.path.join(package_share, "config", "diagnostic_aggregator.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    monitor_lidar = LaunchConfiguration("monitor_lidar")
    monitor_camera = LaunchConfiguration("monitor_camera")
    monitor_color_camera = LaunchConfiguration("monitor_color_camera")
    monitor_depth_camera = LaunchConfiguration("monitor_depth_camera")
    monitor_hardware_safety = LaunchConfiguration("monitor_hardware_safety")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("monitor_lidar", default_value="true"),
            DeclareLaunchArgument("monitor_camera", default_value="true"),
            DeclareLaunchArgument("monitor_color_camera", default_value="true"),
            DeclareLaunchArgument("monitor_depth_camera", default_value="true"),
            DeclareLaunchArgument("monitor_hardware_safety", default_value="false"),
            Node(
                package="studica_robot_monitor",
                executable="robot_monitor",
                name="studica_robot_monitor",
                output="screen",
                parameters=[
                    monitor_config,
                    {
                        "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                        "monitor_lidar": ParameterValue(monitor_lidar, value_type=bool),
                        "monitor_camera": ParameterValue(monitor_camera, value_type=bool),
                        "monitor_color_camera": ParameterValue(
                            monitor_color_camera, value_type=bool
                        ),
                        "monitor_depth_camera": ParameterValue(
                            monitor_depth_camera, value_type=bool
                        ),
                        "monitor_hardware_safety": ParameterValue(
                            monitor_hardware_safety, value_type=bool
                        ),
                    },
                ],
            ),
            Node(
                package="diagnostic_aggregator",
                executable="aggregator_node",
                name="diagnostic_aggregator",
                output="screen",
                parameters=[
                    aggregator_config,
                    {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                ],
            ),
        ]
    )
