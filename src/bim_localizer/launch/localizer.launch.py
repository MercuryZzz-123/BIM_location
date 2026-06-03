from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    yaml_path = PathJoinSubstitution([
        FindPackageShare("bim_bringup"),
        "config",
        "localizer.yaml",
    ])

    return LaunchDescription([
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_link_to_livox_frame",
            arguments=[
                "--x", "0.12057",
                "--y", "0.02329",
                "--z", "0.30881",
                "--roll", "0.0",
                "--pitch", "0.5139946",
                "--yaw", "0.0",
                "--frame-id", "base_link",
                "--child-frame-id", "livox_frame",
            ],
            output="screen",
        ),
        Node(
            package="bim_localizer",
            executable="bim_localizer_node",
            name="bim_localizer",
            output="screen",
            parameters=[yaml_path],
        ),
    ])
