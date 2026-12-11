import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_dir = os.path.dirname(__file__)
    start_px4 = os.path.join(launch_dir, "start_px4.launch.py")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gerar_cabo",
                default_value="true",
                description="Regenera o modelo do cabo antes de iniciar a simulação.",
            ),
            DeclareLaunchArgument(
                "so_sincronizar",
                default_value="false",
                description="Prepara os modelos sem iniciar Gazebo ou PX4.",
            ),
            DeclareLaunchArgument("gui", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(start_px4),
                launch_arguments={
                    "gerar_cabo": LaunchConfiguration("gerar_cabo"),
                    "so_sincronizar": LaunchConfiguration("so_sincronizar"),
                    "gui": LaunchConfiguration("gui"),
                }.items(),
            ),
        ]
    )
