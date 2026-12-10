import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PARAMETER_TYPES = {
    "lidar_ip": str,
    "host_ip": str,
    "cmd_port": int,
    "point_port": int,
    "imu_port": int,
    "discover_port": int,
    "discover_sec": float,
    "fov_start": int,
    "fov_stop": int,
    "xfer_format": int,
    "publish_freq": float,
    "frame_id": str,
    "lidar_topic": str,
    "imu_topic": str,
    "auto_sampling": bool,
    "configure_dest": bool,
    "publish_fill": bool,
    "standby_on_exit": bool,
    "max_range": float,
    "line_num": int,
}


def parse_bool(value):
    value = value.lower()
    if value not in ("true", "false"):
        raise ValueError("Expected 'true' or 'false', got {!r}".format(value))
    return value == "true"


def build(default_xfer, default_rviz):
    share = get_package_share_directory("mid360_agras_driver")
    arguments = [
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(share, "config", "MID360_agras.yaml"),
            description="Path to a ROS 2 parameter YAML file",
        ),
        DeclareLaunchArgument(
            "rviz", default_value=default_rviz, description="Start RViz (true/false)"
        ),
    ]
    for name in PARAMETER_TYPES:
        # Each entry point selects its output format. Other arguments inherit YAML.
        default = default_xfer if name == "xfer_format" else ""
        arguments.append(
            DeclareLaunchArgument(
                name,
                default_value=default,
                description="Override {}; leave empty to use the YAML value".format(name),
            )
        )

    def setup(context, *args, **kwargs):
        def text(name):
            return LaunchConfiguration(name).perform(context)

        overrides = {}
        for name, value_type in PARAMETER_TYPES.items():
            value = text(name)
            if value == "":
                continue
            try:
                converted = parse_bool(value) if value_type is bool else value_type(value)
            except ValueError as error:
                raise ValueError("Invalid launch argument {}: {}".format(name, error)) from error
            # Preserve strings such as frame_id:=off instead of inferring YAML booleans.
            overrides[name] = ParameterValue(converted, value_type=value_type)

        actions = [
            Node(
                package="mid360_agras_driver",
                executable="mid360_agras_driver_node",
                name="mid360_agras_driver",
                output="screen",
                parameters=[text("params_file"), overrides],
            )
        ]
        if parse_bool(text("rviz")):
            actions.append(
                Node(
                    package="rviz2",
                    executable="rviz2",
                    name="rviz2",
                    output="screen",
                    arguments=["-d", os.path.join(share, "rviz", "mid360.rviz")],
                )
            )
        return actions

    return LaunchDescription(arguments + [OpaqueFunction(function=setup)])
