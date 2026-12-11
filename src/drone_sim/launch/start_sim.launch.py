import os
import json 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('drone_sim')
    models_path = os.path.join(pkg_share, 'models')

    # World file
    world_path = os.path.join(pkg_share, 'worlds', 'my_world.sdf')

    # Tether parameter file
    parameters_path = os.path.join(pkg_share, 'parameters', 'tether_parameters.json')

    try:
        with open(parameters_path, 'r') as f:
            params = json.load(f)
        # Compute the total tether length
        total_tether_length = params["num_links"] * params["length"]
        # Leave slack by using 85 percent of the tether length
        spawn_height = str(total_tether_length * 0.85)
        print(f"Calculated spawn height: {spawn_height}m")
    except FileNotFoundError:
        print("WARNING: tether_parameters.json not found; using z=0.3 m.")
        spawn_height = '0.3'
    # ------------------------------------------------

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ]),
        # Start the simulator with the generated world
        launch_arguments={'gz_args': f'{world_path} -v4'}.items()
    )


    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/tether_wrench@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench',
            '/tether_angles@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/custom_drone/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
        ],
        output='screen'
    )

    return LaunchDescription([
        AppendEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=models_path),
        gazebo,
        bridge
    ])
