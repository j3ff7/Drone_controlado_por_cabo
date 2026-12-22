"""Launch a standalone rover orbit, optionally with the tether and sensors."""

import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from drone_sim.rover_orbit import CMD_TOPIC, POSE_TOPIC, RADIAL_TARGETS
from drone_sim.rover_tether_world import TETHER_CASES, build_world, write_sensor_config


def start(context):
    package = Path(get_package_share_directory("drone_sim"))
    models = str(package / "models")
    if os.environ.get("GZ_SIM_RESOURCE_PATH"):
        models += os.pathsep + os.environ["GZ_SIM_RESOURCE_PATH"]
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    tether = LaunchConfiguration("tether").perform(context).lower() == "true"
    tether_case = LaunchConfiguration("tether_case").perform(context)
    link_arg = LaunchConfiguration("tether_links").perform(context)
    neutral_frames = LaunchConfiguration("neutral_frames").perform(context).lower() == "true"
    artifacts = LaunchConfiguration("world_artifacts").perform(context)
    uncapped = LaunchConfiguration("uncapped").perform(context).lower() == "true"
    drive = LaunchConfiguration("drive").perform(context).lower() == "true"
    speed_arg = LaunchConfiguration("speed_mps").perform(context)
    motion_mode = LaunchConfiguration("motion_mode").perform(context)
    radius = float(LaunchConfiguration("radius_m").perform(context))
    heading = LaunchConfiguration("heading_mode").perform(context)
    speed = float(speed_arg) if speed_arg else (0.15 if tether else 0.25)
    if motion_mode in RADIAL_TARGETS:
        if not tether or tether_case != "asymmetric" or not drive or radius != 2.30 or heading != "fixed":
            raise ValueError("Radial tests require asymmetric tether, 2.30 m spawn and fixed heading.")
        speed = float(speed_arg) if speed_arg else 0.03
        if not 0 < speed <= 0.03:
            raise ValueError("Radial speed_mps must be positive and at most 0.03.")
    if motion_mode == "ellipse":
        if not tether or tether_case != "asymmetric" or not drive or radius != 2.30 or heading != "fixed":
            raise ValueError("Ellipse requires asymmetric tether, 2.30 m spawn and its built-in heading.")
        if speed_arg:
            raise ValueError("Ellipse timing is fixed; do not set speed_mps.")
        speed = 0.24
    world_file = package / "worlds/rover_orbit.sdf"
    runtime = None
    if tether:
        if artifacts:
            directory = Path(artifacts).resolve()
            directory.mkdir(parents=True, exist_ok=True)
        else:
            runtime = TemporaryDirectory(prefix="rover-tether-")
            directory = Path(runtime.name)
        world_file = build_world(
            package, directory, radius,
            tether_case, floor_contacts=motion_mode in ("floor_contact", "ellipse"),
            camera=LaunchConfiguration("camera").perform(context),
            link_count=int(link_arg) if link_arg else None,
            uncapped=uncapped,
            neutral_frames=neutral_frames,
        )
        sensor_config = write_sensor_config(package, directory, tether_case)
    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "--force-version", "7", "-s", "-r", str(world_file)],
        additional_env={"GZ_SIM_RESOURCE_PATH": models},
        output="screen",
    )
    prefixes = [os.environ["TETHERED_DRONE_GZ_BRIDGE_PREFIX"]] if os.environ.get(
        "TETHERED_DRONE_GZ_BRIDGE_PREFIX"
    ) else [
        Path.home() / ".local/share" / name / "garden-bridge/opt/ros/humble"
        for name in ("tethered-drone", "drone-cabo")
    ]
    prefix = next((Path(p).expanduser() for p in prefixes
                   if (Path(p).expanduser() / "lib/ros_gz_bridge/parameter_bridge").is_file()), None)
    if prefix is None:
        raise RuntimeError("Garden bridge not found. See the Humble/Garden setup in README.md.")
    bridge = ExecuteProcess(
        cmd=[str(prefix / "lib/ros_gz_bridge/parameter_bridge"),
             f"{CMD_TOPIC}@geometry_msgs/msg/Twist]gz.msgs.Twist"],
        additional_env={
            "LD_LIBRARY_PATH": os.pathsep.join(filter(None, (
                str(prefix / "lib"), os.environ.get("LD_LIBRARY_PATH"),
            ))),
        },
        output="screen",
    )
    poses = Node(
        package="drone_sim", executable="garden_pose_bridge",
        parameters=[{"pose_topic": POSE_TOPIC}], output="screen",
    )
    rover = Node(
        package="drone_sim", executable="rover_orbit",
        parameters=[{
            "radius_m": ParameterValue(LaunchConfiguration("radius_m"), value_type=float),
            "laps": ParameterValue(LaunchConfiguration("laps"), value_type=int),
            "csv_path": ParameterValue(LaunchConfiguration("csv_path"), value_type=str),
            "heading_mode": LaunchConfiguration("heading_mode"),
            "motion_mode": motion_mode,
            "speed_mps": speed,
            "settle_s": 8.0 if tether else 1.0,
        }],
        output="screen",
    )
    processes = [gazebo, bridge, poses]
    if gui:
        # Avoid Garden's combined launcher racing its own child shutdown.
        processes.append(ExecuteProcess(
            cmd=["gz", "sim", "--force-version", "7", "-g", str(world_file)],
            additional_env={"GZ_SIM_RESOURCE_PATH": models},
            output="screen",
        ))
    if drive:
        processes.append(rover)
    if tether:
        processes.append(Node(
            package="drone_sim", executable="tether_angle_sensor",
            arguments=[
                "--config", str(sensor_config),
                *(["--markers"] if gui else []),
            ],
            output="screen",
        ))

    def gazebo_stopped(*_):
        if runtime is not None:
            runtime.cleanup()
        return [EmitEvent(event=Shutdown())]

    return [
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=gazebo_stopped)),
        *(RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[EmitEvent(event=Shutdown())],
        )) for process in processes[1:]),
        *processes,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("radius_m", default_value="2.30"),
        DeclareLaunchArgument("speed_mps", default_value=""),
        DeclareLaunchArgument("laps", default_value="1"),
        DeclareLaunchArgument("heading_mode", default_value="fixed", choices=["fixed", "tangent"]),
        DeclareLaunchArgument("motion_mode", default_value="orbit", choices=["orbit", "ellipse", *RADIAL_TARGETS]),
        DeclareLaunchArgument("camera", default_value="overview", choices=["overview", "side"]),
        DeclareLaunchArgument("csv_path", default_value=""),
        DeclareLaunchArgument("tether", default_value="false"),
        DeclareLaunchArgument("tether_case", default_value="symmetric", choices=list(TETHER_CASES)),
        DeclareLaunchArgument("tether_links", default_value="",
                              description="Override link count, keeping total length and mass."),
        DeclareLaunchArgument("uncapped", default_value="false",
                              description="Run the tethered scenario without real-time pacing."),
        DeclareLaunchArgument("neutral_frames", default_value="false"),
        DeclareLaunchArgument("world_artifacts", default_value="",
                              description="Keep generated world and calibration in this directory."),
        DeclareLaunchArgument("drive", default_value="true"),
        OpaqueFunction(function=start),
    ])
