from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _bridge(context):
    common = {"base_frame": "base_footprint"}
    if LaunchConfiguration("backend").perform(context) == "robot":
        params = dict(
            common,
            host=LaunchConfiguration("host").perform(context),
            protocol=LaunchConfiguration("protocol").perform(context),
            mirror_port=int(LaunchConfiguration("mirror_port").perform(context)),
            allow_motion=LaunchConfiguration("allow_motion").perform(context).lower() == "true",
        )
        key = LaunchConfiguration("key").perform(context)
        if key:
            params["key"] = key
        return [Node(
            package="openmbot_ros", executable="robot_bridge", name="openmbot_bridge",
            output="screen", parameters=[params],
        )]
    return [Node(
        package="openmbot_ros", executable="bridge", name="openmbot_bridge", output="screen",
        parameters=[dict(common, static_sonar_tf=False)],
    )]


def generate_launch_description():
    share = Path(get_package_share_directory("openmbot_ros"))
    description = ParameterValue(
        Command(["xacro ", str(share / "urdf" / "mbot2.urdf.xacro")]), value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="sim", description="sim or robot"),
        DeclareLaunchArgument("host", default_value="", description="Robot host (backend:=robot)"),
        DeclareLaunchArgument("protocol", default_value="mavlink", description="mavlink (default) or legacy link"),
        DeclareLaunchArgument("mirror_port", default_value="0", description="Read-only MAVLink mirror on local UDP"),
        DeclareLaunchArgument("key", default_value="", description="Link key file; empty uses ~/.config/openmbot/link.key"),
        DeclareLaunchArgument("allow_motion", default_value="false", description="Allow /cmd_vel to move the robot"),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz"),
        DeclareLaunchArgument("foxglove", default_value="false", description="Start foxglove_bridge on 8765"),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            parameters=[{"robot_description": description}], output="screen",
        ),
        OpaqueFunction(function=_bridge),
        Node(
            package="rviz2", executable="rviz2", arguments=["-d", str(share / "rviz" / "twin.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")), output="screen",
        ),
        Node(
            package="foxglove_bridge", executable="foxglove_bridge",
            parameters=[{"port": 8765}],
            condition=IfCondition(LaunchConfiguration("foxglove")), output="screen",
        ),
    ])
