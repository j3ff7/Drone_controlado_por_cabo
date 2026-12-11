# Tethered Drone Simulation

This repository models an X500 quadrotor connected to a discretized tether.
PX4 SITL runs the flight controller, Gazebo Sim models the vehicle and tether,
and ROS 2 carries pose and force measurements for validation.

## Run the 30-link X500 scenario

The development baseline uses Gazebo Garden, ROS 2 Humble, and PX4 SITL.
The tether is 2.4 m long (30 segments of 0.08 m) with a linear density of
0.04 kg/m. The launch loads the X500, tether, and a low anchor post. It does
not replace the X500 with a static mast.

Build PX4 with `make px4_sitl` in the PX4 checkout before launching. The launch
looks for `px4/PX4-Autopilot` under this repository, then a top-level
`PX4-Autopilot` directory here or in your home directory. Set
`PX4_AUTOPILOT_DIR` to use another checkout. The standard
`4001_gz_x500` airframe is sufficient; no PX4 source modification is required
for the basic setup.

With the OSRF apt repository configured, extract the Humble Garden bridge
into a user-local prefix. This does not replace the system Fortress bridge:

```bash
mkdir -p "$HOME/.local/share/tethered-drone/garden-bridge"
download_dir="$(mktemp -d)"
(
  cd "$download_dir" &&
  apt download ros-humble-ros-gzgarden-bridge ros-humble-ros-gzgarden-interfaces &&
  for package in ./*.deb; do
    dpkg-deb -x "$package" "$HOME/.local/share/tethered-drone/garden-bridge" || exit
  done
)
```

An existing bridge installed for the previous version is also detected.
For a different prefix, set `TETHERED_DRONE_GZ_BRIDGE_PREFIX` to the directory
containing `lib/ros_gz_bridge/parameter_bridge`.

From the repository root:

```bash
source /opt/ros/humble/setup.bash
colcon --log-base log/drone-sim build --base-paths src/drone_sim \
  --build-base build/drone-sim --install-base install/drone-sim \
  --symlink-install --packages-select drone_sim
source install/drone-sim/local_setup.bash
ros2 launch drone_sim start_post.launch.py
```

Use `gui:=false` for a server-only run, `prepare_only:=true` to generate the
world without starting the simulator, or `regenerate_tether:=false` to use
the checked-in tether model. The generated world and startup log are saved
in `build/px4-post-*` and the PX4 checkout is not modified. Stop the launch
with Ctrl+C.

## Check telemetry

In a second terminal with ROS 2 Humble sourced:

```bash
ros2 topic echo --once /world/default/pose/info
ros2 topic echo --once /tether/root_wrench
ros2 topic echo --once /tether/tip_wrench
```

Look for `x500_tethered` and `catenary_post` in the pose stream.
The root wrench is measured near the drone; the tip wrench is measured near
the post. Both are `geometry_msgs/msg/WrenchStamped`, not scalar tensions.
The Humble pose adapter preserves entity names and simulation timestamps.

After sourcing the workspace, `ros2 run drone_sim validation_collector`
records the scenario's pose and force data under `results/validation`.
The `catenary_validation_mission` and `post_validation_mission` nodes
additionally require PX4-compatible `px4_msgs` and a Micro XRCE-DDS agent.
Verify the telemetry and post attachment before attempting either mission.
On Garden, an earlier startup showed an initial post displacement of about
4 cm and a warning about the post joint. Telemetry delivery does not validate
the anchor as a fixed physical reference.

## Analyze recorded data

From the repository root with the workspace sourced:

```bash
ros2 run drone_sim validate_catenary results/validation/mission_009 \
  --output /tmp/catenary_validation.csv
python3 src/drone_sim/scripts/validate_telemetry.py --output /tmp/post-comparison
```

The catenary validator compares simulated geometry, terminal angles, and
forces with the analytical reference. The post comparison script reports
angle statistics separately because the two recordings use different frames.
The comparison script requires NumPy, pandas, and Matplotlib.

## Repository layout

- `src/drone_sim`: ROS 2 nodes, launch files, SDF models, and parameters.
- `Gazebo` and `models`: standalone model assets.
- `Chrono` and `Coppelia`: separate modeling experiments.
- `results`: recorded validation datasets and plots.

For the standalone custom drone in `Gazebo/custom_drone`, add both the
`Gazebo` and `models` directories to `GZ_SIM_RESOURCE_PATH` so Gazebo can
resolve its meshes and the `flexible_tether` model.

## Migrate existing scripts

Rebuild the workspace after switching to this version and source the new
overlay in a fresh terminal. Update scripts to use the `drone_sim` package,
`start_post.launch.py`, and the `/tether/root_wrench` and
`/tether/tip_wrench` topics. These ROS names are not backward compatible.
The previous interface is available at commit `2e96c29`.

Historical plots and the saved CoppeliaSim scene are retained as binary
artifacts; the editable Lua source is in `Coppelia/Scripts`. Recorded data and
external tools may still refer to earlier entity, model, or topic names.
