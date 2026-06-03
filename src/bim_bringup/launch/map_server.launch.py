from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    yaml_path = PathJoinSubstitution([
        FindPackageShare("bim_bringup"),
        "config",
        "map_server.yaml",
    ])

    return LaunchDescription([
        Node(
            package="bim_map_server",
            executable="bim_map_server",
            name="bim_map_server",
            output="screen",
            parameters=[yaml_path],
        ),
    ])
