"""Run the Pi safety gate in shadow mode; never connect output to a motor topic."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("asn_safety"), "config", "shadow_gate.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_config),
        DeclareLaunchArgument("command_topic", default_value="/nav2_validation_cmd_vel"),
        DeclareLaunchArgument("output_topic", default_value="/safety/shadow_cmd_vel"),
        Node(
            package="asn_safety",
            executable="nav2_heartbeat_node",
            name="nav2_heartbeat",
            output="screen",
            parameters=[LaunchConfiguration("params_file")],
        ),
        Node(
            package="asn_safety",
            executable="safety_gate_node",
            name="safety_gate",
            output="screen",
            parameters=[
                LaunchConfiguration("params_file"),
                {"command_topic": LaunchConfiguration("command_topic"),
                 "output_topic": LaunchConfiguration("output_topic")}],
        ),
    ])
