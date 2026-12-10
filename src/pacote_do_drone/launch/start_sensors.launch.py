from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pacote_do_drone',
            executable='sensors',
            name='sensors_node',
            output='screen'
        )
    ])
