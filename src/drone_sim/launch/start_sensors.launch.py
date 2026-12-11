from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='drone_sim',
            executable='sensors',
            name='sensores_node',
            output='screen'
        )
    ])
