
import copy
import json
import os
from pathlib import Path
from shlex import quote
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from drone_sim.tether_sdf_frames import neutral_segment_frames


# ============================================================
# SETTINGS
# ============================================================

def find_package():
    root = os.environ.get("TETHERED_DRONE_ROOT")
    candidates = [Path(root).expanduser()] if root else []
    cwd = Path.cwd()
    candidates.extend((cwd, *cwd.parents, *Path(__file__).resolve().parents))
    for candidate in candidates:
        package = candidate / "src" / "drone_sim"
        if (package / "models" / "build_tether.py").is_file():
            return package
    raise FileNotFoundError("Run from the repository root or set TETHERED_DRONE_ROOT.")


PACKAGE_DIR = find_package()
PROJECT_ROOT = PACKAGE_DIR.parents[1]
PX4_DIR = Path(os.environ["PX4_AUTOPILOT_DIR"]).expanduser().resolve() if (
    os.environ.get("PX4_AUTOPILOT_DIR")
) else next(
    (path for path in (
        PROJECT_ROOT / "px4" / "PX4-Autopilot",
        PROJECT_ROOT / "PX4-Autopilot",
        Path.home() / "PX4-Autopilot",
    ) if path.is_dir()),
    PROJECT_ROOT / "px4" / "PX4-Autopilot",
)

MODELS_SIM_DIR = os.path.join(
    PACKAGE_DIR,
    "models",
    "models_sim",
)

BUILD_TETHER_SCRIPT = os.path.join(
    PACKAGE_DIR,
    "models",
    "build_tether.py",
)

CATENARY_TETHER_PARAMETERS = os.path.join(
    PACKAGE_DIR,
    "tether_package",
    "parameters",
    "tether_parameters_catenary.json",
)

PX4_WORLD_SDF = os.path.join(
    PX4_DIR,
    "Tools",
    "simulation",
    "gz",
    "worlds",
    "default.sdf",
)

PX4_MODELS_DIR = os.path.join(
    PX4_DIR,
    "Tools",
    "simulation",
    "gz",
    "models",
)

CONNECTION_WORLD_SDF = os.path.join(
    MODELS_SIM_DIR,
    "tethered_system",
    "world.sdf",
)

PX4_BIN = os.path.join(
    PX4_DIR,
    "build",
    "px4_sitl_default",
    "bin",
    "px4",
)

PX4_ROOTFS = Path(PX4_BIN).parents[1] / "rootfs"


# ============================================================
# MODEL AND INSTANCE NAMES
# ============================================================

DRONE_BRIDGE_MODEL_NAME = "x500_tethered"
ROS_DISTRO = os.environ.get("ROS_DISTRO", "humble")
ROS_SETUP = Path("/opt/ros") / ROS_DISTRO / "setup.bash"
GARDEN_BRIDGE = Path.home() / ".local/share/tethered-drone/garden-bridge/opt/ros/humble"
LEGACY_GARDEN_BRIDGE = Path.home() / ".local/share/drone-cabo/garden-bridge/opt/ros/humble"
CUSTOM_AIRFRAMES = ("4022_gz_x500_tethered", "4022_gz_x500_cabo")


# ============================================================
# WORLD ASSEMBLY
# ============================================================

def assemble_px4_world(runtime_world):
    """Append the tethered system to the default PX4 world."""

    px4_world = ET.parse(PX4_WORLD_SDF)

    px4_root = px4_world.getroot()
    px4_root.set("version", "1.10")

    world = px4_root.find("world")

    if world is None:
        raise ValueError(
            f"PX4 SDF is missing <world>: {PX4_WORLD_SDF}"
        )

    physics = world.find("physics")

    if physics is None:
        raise ValueError(
            f"PX4 SDF is missing <physics>: {PX4_WORLD_SDF}"
        )

    for name, value in (
        ("max_step_size", "0.004"),
        ("real_time_update_rate", "250"),
    ):

        element = physics.find(name)

        if element is None:
            element = ET.SubElement(physics, name)

        element.text = value

    fragment = ET.parse(CONNECTION_WORLD_SDF).getroot()

    world_fragment = fragment.find("world")

    if world_fragment is None:
        raise ValueError(
            f"Connection SDF is missing <world>: {CONNECTION_WORLD_SDF}"
        )

    for element in world_fragment:
        world.append(copy.deepcopy(element))

    ET.indent(px4_world, space="  ")

    px4_world.write(
        runtime_world,
        encoding="utf-8",
        xml_declaration=True,
    )


# ============================================================
# ERROR HANDLING
# ============================================================

def abort_launch(actions, message):

    actions.append(
        LogInfo(
            msg=f"[start_px4] ERROR: {message}"
        )
    )

    actions.append(
        EmitEvent(
            event=Shutdown(reason=message)
        )
    )

    return actions


# ============================================================
# STARTUP SCRIPT
# ============================================================

def build_startup_script(runtime_dir, gui, autostart):
    """Start Gazebo, the ROS bridge, and PX4."""

    bridge_prefix = os.environ.get("TETHERED_DRONE_GZ_BRIDGE_PREFIX")
    if not bridge_prefix and ROS_DISTRO == "humble":
        bridge_prefix = str(next(
            (path for path in (GARDEN_BRIDGE, LEGACY_GARDEN_BRIDGE)
             if (path / "lib/ros_gz_bridge/parameter_bridge").is_file()),
            GARDEN_BRIDGE,
        ))
    bridge = "ros2 run ros_gz_bridge parameter_bridge"
    pose_bridge_arg = "'/world/default/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'"
    pose_bridge_process = ""
    if bridge_prefix:
        prefix = Path(bridge_prefix).expanduser().resolve()
        executable = prefix / "lib/ros_gz_bridge/parameter_bridge"
        if not executable.is_file():
            raise FileNotFoundError(
                f"Gazebo bridge not found: {executable}. "
                "See the Humble and Gazebo Garden instructions in README.md."
            )
        bridge = (
            f'LD_LIBRARY_PATH={quote(str(prefix / "lib"))}:${{LD_LIBRARY_PATH:-}} '
            f"{quote(str(executable))}"
        )
        if ROS_DISTRO == "humble":
            pose_bridge_arg = ""
            pose_bridge_process = """
"$(ros2 pkg prefix drone_sim)/lib/drone_sim/garden_pose_bridge" &
PID_POSES=$!
SIM_PIDS+=("$PID_POSES")
"""
    resources = quote(f"{runtime_dir}:{MODELS_SIM_DIR}:{PX4_MODELS_DIR}")

    return f'''#!/usr/bin/env bash

set -eo pipefail

# Save the startup log
exec > >(tee {quote(str(runtime_dir / "startup.log"))}) 2>&1

echo "=========================================="
echo "[start_px4] Starting simulation"
echo "[start_px4] Date: $(date)"
echo "[start_px4] GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH"
echo "=========================================="

# --------------------------------------------------
# ROS 2 environment
# --------------------------------------------------

source {quote(str(ROS_SETUP))}

# Snap VS Code may inject libraries that conflict with
# native Gazebo binaries.
unset SNAP SNAP_NAME SNAP_INSTANCE SNAP_COMMON SNAP_DATA SNAP_USER_DATA \\
  SNAP_USER_COMMON SNAP_REVISION SNAP_ARCH SNAP_LIBRARY_PATH

export WORLD=default


# --------------------------------------------------
# Model search paths
# --------------------------------------------------

export GZ_SIM_RESOURCE_PATH={resources}${{GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}}


SIM_PIDS=()


# --------------------------------------------------
# Process shutdown
# --------------------------------------------------

stop_simulation() {{

  status=$?

  trap - EXIT INT TERM HUP

  echo "[start_px4] Stopping Gazebo, the ROS bridge, and PX4..."

  for pid in "${{SIM_PIDS[@]}}"; do
    kill -INT "$pid" 2>/dev/null || true
  done

  sleep 2

  for pid in "${{SIM_PIDS[@]}}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done

  for pid in "${{SIM_PIDS[@]}}"; do
    wait "$pid" 2>/dev/null || true
  done

  exit "$status"
}}

trap 'status=$?; echo "[start_px4] ERROR at line $LINENO (status $status)"' ERR

trap stop_simulation EXIT
trap 'exit 0' INT
trap 'exit 143' TERM HUP


# --------------------------------------------------
# Wait for the Gazebo world
# --------------------------------------------------

wait_for_world() {{

  for i in $(seq 1 120); do

    if gz topic -l | grep -Fx "/world/$WORLD/clock" >/dev/null; then
      return 0
    fi
    if ! kill -0 "$PID_GZ" 2>/dev/null; then
      break
    fi

    sleep 1

  done

  echo "[start_px4] ERROR: the default PX4 world did not become available." >&2

  exit 1
}}


# --------------------------------------------------
# Gazebo startup
# --------------------------------------------------

echo "[start_px4] Starting Gazebo with the default PX4 world..."

gz sim {"-s " if not gui else ""}-r -v 2 {quote(str(runtime_dir / "default.sdf"))} &

PID_GZ=$!

SIM_PIDS+=("$PID_GZ")


wait_for_world


# --------------------------------------------------
# Gazebo to ROS 2 bridge
# --------------------------------------------------

echo "[start_px4] Starting the Gazebo to ROS 2 pose and force bridges..."

{bridge} \\
  {pose_bridge_arg} \\
  '/tether/root_wrench@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench' \\
  '/tether/tip_wrench@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench' &

PID_BRIDGE=$!

SIM_PIDS+=("$PID_BRIDGE")
{pose_bridge_process}

sleep 2
for pid in "${{SIM_PIDS[@]}}"; do
  kill -0 "$pid" 2>/dev/null || wait "$pid" || exit "$?"
done

echo "[start_px4] Pose and force bridges started."


# --------------------------------------------------
# PX4 startup
# --------------------------------------------------

echo "[start_px4] Starting PX4 (airframe {autostart})..."

(
  unset PX4_GZ_MODEL PX4_SIM_MODEL
  export PX4_GZ_STANDALONE=1
  export PX4_GZ_WORLD="$WORLD"
  export PX4_GZ_MODEL_NAME="{DRONE_BRIDGE_MODEL_NAME}"
  export PX4_SYS_AUTOSTART={autostart}
  exec {quote(PX4_BIN)} -d -i 0 -w {quote(str(runtime_dir))} {quote(str(PX4_ROOTFS / "etc"))}
) &

PID_DRONE=$!


# --------------------------------------------------
SIM_PIDS+=("$PID_DRONE")


# --------------------------------------------------
# Wait for simulation shutdown
# --------------------------------------------------

set +e

wait -n "${{SIM_PIDS[@]}}"

status=$?

set -e

exit "$status"

'''


# ============================================================
# PREPARATION AND STARTUP
# ============================================================

def prepare_and_launch(context, *args, **kwargs):

    actions = []

    regenerate_tether = (
        LaunchConfiguration("regenerate_tether")
        .perform(context)
        .lower() == "true"
    )

    prepare_only = (
        LaunchConfiguration("prepare_only")
        .perform(context)
        .lower() == "true"
    )
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    post_collision = LaunchConfiguration("post_collision").perform(context).lower()
    post_contact_sensor = LaunchConfiguration("post_contact_sensor").perform(context).lower() == "true"
    if post_collision not in ("true", "false"):
        return abort_launch(actions, "post_collision must be true or false.")
    if post_contact_sensor and post_collision == "false":
        return abort_launch(actions, "post_contact_sensor requires post_collision:=true.")
    airframes = PX4_ROOTFS / "etc/init.d-posix/airframes"
    airframe = next(
        (name for name in CUSTOM_AIRFRAMES if (airframes / name).is_file()),
        "4001_gz_x500",
    )
    autostart = airframe.split("_", 1)[0]

    required = [
        ROS_SETUP, PX4_WORLD_SDF,
        CONNECTION_WORLD_SDF,
        Path(MODELS_SIM_DIR) / "x500_tethered/model.sdf",
        Path(MODELS_SIM_DIR) / "catenary_post/model.sdf",
    ]
    if not prepare_only:
        required.extend((PX4_BIN, airframes / airframe))
    for path in required:
        if not Path(path).is_file():
            return abort_launch(actions, f"File or executable not found: {path}")

    try:
        link_arg = LaunchConfiguration("tether_links").perform(context)
        tip_limit_arg = LaunchConfiguration("tip_joint_limit_deg").perform(context)
        tip_type_arg = LaunchConfiguration("tip_joint_type").perform(context)
        neutral = LaunchConfiguration("neutral_frames").perform(context).lower() == "true"
        if not regenerate_tether and (link_arg or neutral or tip_limit_arg or tip_type_arg):
            raise ValueError("Tether overrides require regenerate_tether:=true.")
        build_dir = PROJECT_ROOT / "build"
        build_dir.mkdir(exist_ok=True)
        runtime_dir = Path(tempfile.mkdtemp(prefix="px4-post-", dir=build_dir))
        # Manual recorders and flight scripts compare their own domain against this file.
        ros_domain = os.environ.get("ROS_DOMAIN_ID", "0") or "0"
        (runtime_dir / "ros_domain_id").write_text(ros_domain + "\n")
        if regenerate_tether:
            parameters = Path(CATENARY_TETHER_PARAMETERS)
            # Post scenario default since 2026-12-21: an unlimited ball terminal joint.
            # The +/-40 deg universal stops triggered DART isSymmetric aborts in orbit
            # (docs/X500_ANCHOR_DART_HANDOFF.md). A limit override implies universal.
            tip_type = tip_type_arg or ("universal" if tip_limit_arg else "ball")
            if tip_type not in ("universal", "ball"):
                raise ValueError("tip_joint_type must be universal or ball.")
            if tip_limit_arg and tip_type == "ball":
                raise ValueError("tip_joint_limit_deg requires tip_joint_type:=universal.")
            settings = json.loads(parameters.read_text())
            if link_arg:
                count = int(link_arg)
                if not 3 <= count <= 96:
                    raise ValueError("Use 3 to 96 links to preserve cable length and mass.")
                length = settings["num_links"] * settings["length"]
                settings.update(num_links=count, length=length / count)
            if tip_limit_arg:
                limit = float(tip_limit_arg)
                if not 0 < limit <= 85:
                    raise ValueError("tip_joint_limit_deg must be in (0, 85].")
                settings["tip_joint_limit_deg"] = limit
            settings["tip_joint_type"] = tip_type
            parameters = runtime_dir / "tether_parameters.json"
            parameters.write_text(json.dumps(settings, indent=2) + "\n")
            subprocess.run(
                [
                    "python3",
                    BUILD_TETHER_SCRIPT,
                    "--parameters",
                    str(parameters),
                    "--output-dir",
                    str(runtime_dir / "tether"),
                ],
                capture_output=True,
                text=True,
                timeout=120,
                check=True,
            )
            if neutral:
                sdf = runtime_dir / "tether/model.sdf"
                tree = ET.parse(sdf)
                axes = neutral_segment_frames(tree.find("model"))
                (runtime_dir / "segment_axes.json").write_text(json.dumps(axes))
                tree.write(sdf, encoding="utf-8", xml_declaration=True)
        else:
            shutil.copytree(Path(MODELS_SIM_DIR) / "tether", runtime_dir / "tether")
        if post_collision == "false" or post_contact_sensor:
            post_dir = runtime_dir / "catenary_post"
            shutil.copytree(Path(MODELS_SIM_DIR) / "catenary_post", post_dir)
            post_sdf = post_dir / "model.sdf"
            post_tree = ET.parse(post_sdf)
            post_link = post_tree.find("./model/link[@name='base_link']")
            collision = None if post_link is None else post_link.find(
                "./collision[@name='post_collision']"
            )
            if collision is None:
                raise ValueError("Could not find the catenary post collision geometry.")
            if post_contact_sensor:
                sensor = ET.SubElement(post_link, "sensor", name="post_contacts", type="contact")
                ET.SubElement(sensor, "always_on").text = "true"
                contact = ET.SubElement(sensor, "contact")
                ET.SubElement(contact, "collision").text = collision.attrib["name"]
            else:
                post_link.remove(collision)
            ET.indent(post_tree, space="  ")
            post_tree.write(post_sdf, encoding="utf-8", xml_declaration=True)
        assemble_px4_world(runtime_dir / "default.sdf")
        if prepare_only:
            return [LogInfo(msg=f"[start_px4] Scenario prepared in {runtime_dir}")]
        script = build_startup_script(runtime_dir, gui, autostart)
    except subprocess.CalledProcessError as error:
        return abort_launch(actions, f"build_tether.py failed: {error.stderr}")
    except (OSError, ET.ParseError, ValueError, subprocess.TimeoutExpired) as error:
        return abort_launch(actions, str(error))

    process = ExecuteProcess(cmd=["bash", "-c", script], output="screen")
    sensor_actions = []
    if LaunchConfiguration("angle_sensors").perform(context).lower() == "true":
        config = LaunchConfiguration("angle_sensor_config").perform(context)
        arguments = ["--config", config] if config else []
        if gui:
            arguments.append("--markers")
        sensor_actions.append(Node(
            package="drone_sim", executable="tether_angle_sensor",
            arguments=arguments, output="screen",
        ))
    return [
        LogInfo(msg=f"[start_px4] Scenario: {runtime_dir} | ROS 2: {ROS_DISTRO} "
                    f"| post_collision:={post_collision} "
                    f"| ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0') or '0'}"),
        RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[EmitEvent(event=Shutdown())],
        )),
        process,
        *sensor_actions,
    ]


# ============================================================
# LAUNCH DESCRIPTION
# ============================================================

def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "regenerate_tether",
            default_value="true",
            description="Regenerate the tether model before starting the simulation.",
        ),

        DeclareLaunchArgument(
            "prepare_only",
            default_value="false",
            description="Prepare the world and tether without starting Gazebo or PX4.",
        ),

        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("tether_links", default_value=""),
        DeclareLaunchArgument("tip_joint_limit_deg", default_value="",
                              description="Override the symmetric limits of the terminal joint."),
        DeclareLaunchArgument("tip_joint_type", default_value="",
                              description="Terminal joint type: ball (default) or universal; "
                                          "a tip_joint_limit_deg override implies universal."),
        DeclareLaunchArgument("neutral_frames", default_value="false"),
        DeclareLaunchArgument(
            "post_collision", default_value="true",
            description="Enable collision on the post only, without changing its joint.",
        ),
        DeclareLaunchArgument(
            "post_contact_sensor", default_value="false",
            description="Publish native Gazebo contacts from the existing post collider.",
        ),
        DeclareLaunchArgument(
            "angle_sensors", default_value="true",
            description="Publish both virtual tether angle sensors.",
        ),
        DeclareLaunchArgument(
            "angle_sensor_config", default_value="",
            description="Optional JSON sensor configuration path.",
        ),

        OpaqueFunction(
            function=prepare_and_launch
        ),

    ])
