import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('mid360_to_2d'),
        'config', 'mid360_to_2d.yaml')
    return LaunchDescription([
        Node(
            package='mid360_to_2d',
            executable='mid360_to_2d_node',
            name='mid360_to_2d',
            parameters=[config],
            output='screen',
        ),
    ])
