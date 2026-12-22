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
                "regenerate_tether",
                default_value="true",
                description="Regenerate the tether model before starting the simulation.",
            ),
            DeclareLaunchArgument(
                "prepare_only",
                default_value="false",
                description="Prepare the models without starting Gazebo or PX4.",
            ),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("tether_links", default_value=""),
            DeclareLaunchArgument("tip_joint_limit_deg", default_value=""),
            DeclareLaunchArgument("tip_joint_type", default_value=""),
            DeclareLaunchArgument("neutral_frames", default_value="false"),
            DeclareLaunchArgument("post_collision", default_value="true"),
            DeclareLaunchArgument("post_contact_sensor", default_value="false"),
            DeclareLaunchArgument("angle_sensors", default_value="true"),
            DeclareLaunchArgument("angle_sensor_config", default_value=""),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(start_px4),
                launch_arguments={
                    "regenerate_tether": LaunchConfiguration("regenerate_tether"),
                    "prepare_only": LaunchConfiguration("prepare_only"),
                    "gui": LaunchConfiguration("gui"),
                    "tether_links": LaunchConfiguration("tether_links"),
                    "tip_joint_limit_deg": LaunchConfiguration("tip_joint_limit_deg"),
                    "tip_joint_type": LaunchConfiguration("tip_joint_type"),
                    "neutral_frames": LaunchConfiguration("neutral_frames"),
                    "post_collision": LaunchConfiguration("post_collision"),
                    "post_contact_sensor": LaunchConfiguration("post_contact_sensor"),
                    "angle_sensors": LaunchConfiguration("angle_sensors"),
                    "angle_sensor_config": LaunchConfiguration("angle_sensor_config"),
                }.items(),
            ),
        ]
    )
