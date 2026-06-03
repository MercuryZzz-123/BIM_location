from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    source_config = Path("/home/zyj/bim_ws/src/bim_bringup/config/plane_init.yaml")
    default_config = (
        str(source_config)
        if source_config.exists()
        else PathJoinSubstitution([
            FindPackageShare("bim_bringup"),
            "config",
            "plane_init.yaml",
        ])
    )

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_config,
        description="YAML parameters for bim_plane_init_node",
    )

    return LaunchDescription([
        params_arg,
        Node(
            package="bim_plane_init",
            executable="bim_plane_init_node",
            name="bim_plane_init",
            output="screen",
            parameters=[LaunchConfiguration("params_file")],
        ),
    ])
