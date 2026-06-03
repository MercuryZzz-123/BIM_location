from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    yaml_path = PathJoinSubstitution([
        FindPackageShare("bim_bringup"),
        "config",
        "verifier.yaml",
    ])

    return LaunchDescription([
        Node(
            package="bim_verifier",
            executable="bim_verifier",
            name="bim_verifier",
            output="screen",
            parameters=[yaml_path],
        ),
    ])
