from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("openmbot_ros")) / "rviz" / "sim.rviz"
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz"),
        Node(package="openmbot_ros", executable="bridge", output="screen"),
        Node(
            package="rviz2", executable="rviz2", arguments=["-d", str(config)],
            condition=IfCondition(LaunchConfiguration("rviz")), output="screen",
        ),
    ])
