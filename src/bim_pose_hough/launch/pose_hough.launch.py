from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    yaml_path = PathJoinSubstitution([
        FindPackageShare("bim_bringup"),
        "config",
        "pose_hough.yaml",
    ])

    return LaunchDescription([
        Node(
            package="bim_pose_hough",
            executable="bim_pose_hough",
            name="bim_pose_hough",
            output="screen",
            parameters=[yaml_path],
        ),
    ])
