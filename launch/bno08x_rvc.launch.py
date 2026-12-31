import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("bno08x_rvc"), "config", "bno08x_rvc.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=config),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        Node(package="bno08x_rvc", executable="bno08x_rvc_node", name="bno08x_rvc", output="screen",
             parameters=[LaunchConfiguration("params_file"), {"port": LaunchConfiguration("port")}]),
    ])
