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

## Virtual tether angle sensors

To add a sensor to another Gazebo robot, follow the
[integration tutorial](docs/TETHER_ANGLE_SENSOR_INTEGRATION.md).
For the sensor setup and rover experiments in Portuguese, see the
[student reproduction guide](docs/GUIA_SENSOR_ANGULAR_E_TESTES_ROVER.md).
For terminal force measurements, see the hanging-tether calibrations:
[free end](docs/TETHER_TENSION_STAGE_1.md) and
[proof mass](docs/TETHER_TENSION_STAGE_2.md). The
[horizontal drop](docs/TETHER_TENSION_STAGE_3.md) checks damping and
records the transient loads at both joints.
The [cable-only wind test](docs/TETHER_WIND_TEST.md) checks the response
to a lateral wind pulse and the return toward static equilibrium.

`start_post.launch.py` starts one sensor instance per endpoint. RGB axes
(+X red, +Y green, +Z blue) show each sensor frame in Gazebo; the yellow
arrow shows the local cable direction into the tether. These are GUI
markers, not physical links or collisions. The sensor still publishes
with `gui:=false`; use `angle_sensors:=false` to disable it entirely.

With ROS 2 and the overlay sourced in another terminal:

```bash
ros2 topic echo --qos-reliability best_effort /tether/drone/angles_sensor_deg
ros2 topic echo --qos-reliability best_effort /tether/anchor/angles_sensor_deg
```

For both `/tether/drone` and `/tether/anchor`, the stamped topics
`direction_sensor` and `direction_world` carry unit vectors.
`angles_sensor_deg` and `angles_world_deg` carry azimuth in `vector.x`
and elevation in `vector.y` (degrees; `vector.z` is unused). Azimuth is
measured from +X toward +Y; elevation is positive toward -Z in the frame
identified in the message header. Azimuth is NaN when the horizontal
projection of the unit vector is at or below 1e-6. The original
`validation_collector` CSV keeps its world-frame, positive-up convention.

The drone mount follows `tether_root`, fixed to `base_link`, and uses
`segment_1 -> segment_2`. The anchor mount is 0.1515 m above the post
model origin, aligned with its `base_link` in this model, and uses
`tether_tip -> last segment`. The last segment is found by numeric suffix.
Both directions come from local cable geometry, not from force readings.
The sensor frames `drone_tether_sensor` and `anchor_tether_sensor` are
also published on `/tf` with Gazebo simulation timestamps.

Reuse the sensor by changing the mount, `mount_xyz_m`, `mount_rpy_deg`,
and span selectors in
[`tether_angle_sensors.json`](src/drone_sim/tether_package/parameters/tether_angle_sensors.json).
Pass a custom file with `angle_sensor_config:=/absolute/path/to/sensors.json`,
or start the node separately with
`ros2 run drone_sim tether_angle_sensor --config /absolute/path/to/sensors.json --markers`.
The pose input follows the project's Gazebo Pose_V convention: model
poses in world coordinates, link poses relative to their respective models.

## Rover-only orbit test

With ROS 2 Humble, Gazebo Garden, and the same Garden bridge and workspace
overlay sourced as above:

```bash
ros2 launch drone_sim rover_orbit.launch.py csv_path:=/tmp/rover-orbit.csv
```

The rover starts at (2.30, 0) and drives counterclockwise around the orange
anchor marker at (0, 0). The yellow marker denotes the rover's forward
direction, which the controller keeps aligned with world +X using
Gazebo pose feedback. By default it stops after one lap at 0.25 m/s.
This test does not start PX4, attach a cable, or run the angle sensors.

Use `gui:=false` for a headless run. `radius_m`, `speed_mps`, and `laps`
are configurable; the spawn stays at (2.30, 0) and the rover steers toward
the requested radius. The optional CSV logs simulated time, world position,
yaw, radial error, lap progress, and body-frame velocity commands.
Press Ctrl+C to close the simulation after inspecting it.

## Rover orbit with tether

After rebuilding the overlay, run the same launch with `tether:=true`:

```bash
ros2 launch drone_sim rover_orbit.launch.py tether:=true csv_path:=/tmp/rover-tether-orbit.csv
```

The anchor and rover mounts are both 0.50 m above the floor at spawn.
The 30-link, 2.40 m tether starts in a downward sag with 0.10 m of
length beyond the default 2.30 m separation. The rover waits 8 simulated
seconds, then orbits at 0.15 m/s, keeping its heading aligned with world +X.
Use `drive:=false` for the stationary check or `gui:=false` to run headless.
The original no-tether behavior remains the default.

To repeat the test with a 1.00 m rover mast (1.20 m attachment height
above the floor), use the asymmetric case. The 0.50 m anchor is unchanged.
This uses 32 links of 0.08 m (2.56 m of cable), keeping the same orbit.
With ROS 2 and the overlay sourced, start the recorder in one terminal:

```bash
python3 src/drone_sim/scripts/check_rover_tether.py \
  build/rover-tether-asymmetric/measurements.csv --tether-case asymmetric
```

Then launch in another sourced terminal:

```bash
ros2 launch drone_sim rover_orbit.launch.py tether:=true tether_case:=asymmetric \
  csv_path:=build/rover-tether-asymmetric/orbit.csv
```

For a matched pair, repeat with `symmetric` in both commands and use the
`build/rover-tether-symmetric` output directory. Generate both sets of
report figures from the repository root:

```bash
matlab -batch "addpath('MATLAB'); plot_rover_tether_validation('build/rover-tether-symmetric/measurements.csv','build/rover-tether-asymmetric/measurements.csv')"
```

The figures accompany [the validation report](docs/rover_tether_validation/main.tex).

### Tangent heading

Use `heading_mode:=tangent` to turn the rover along the counterclockwise
orbit. It aligns its nose with the tangent during settling, then drives one
full lap. At spawn on world +X, the forward direction is +Y (90 degrees).
The default `heading_mode:=fixed` remains unchanged.

```bash
ros2 launch drone_sim rover_orbit.launch.py tether:=true \
  tether_case:=symmetric heading_mode:=tangent \
  csv_path:=build/rover-tether-tangent/symmetric/orbit.csv

ros2 launch drone_sim rover_orbit.launch.py tether:=true \
  tether_case:=asymmetric heading_mode:=tangent \
  csv_path:=build/rover-tether-tangent/asymmetric/orbit.csv
```

Run the two launches separately. To record the sensors, start the same
recorder with the matching `--tether-case`, the corresponding output
directory, and `--duration 115`. The orbit CSV includes the measured yaw,
reference yaw, and wrapped heading error. For a quasi-static cable,
the anchor azimuth sweeps through a full turn while the rover sees the
cable near +90 degrees in its own sensor frame.

In the default 2.30 m, 0.15 m/s tangent-heading runs, both cases completed
one lap in 108.4 simulated seconds including settling. The maximum heading
error relative to the orbit tangent was 0.0015 degrees in both cases.
The minimum sampled cable clearance estimates were 0.190 m (symmetric)
and 0.368 m (asymmetric). Across the interval from 12 to 100 simulated
seconds after recording began, rover azimuth ranged from 89.96 to
90.05 degrees (symmetric) and 89.80 to 90.16 degrees (asymmetric).
The recordings and MATLAB plots are under `build/rover-tether-tangent`.

### Near-taut radial test

With the Humble environment and the rebuilt overlay sourced in both
terminals, start the recorder:

```bash
python3 src/drone_sim/scripts/check_rover_tether.py \
  build/rover-near-taut/measurements.csv --tether-case asymmetric --duration 65
```

Launch the test in the second terminal:

```bash
ros2 launch drone_sim rover_orbit.launch.py tether:=true tether_case:=asymmetric \
  motion_mode:=near_taut csv_path:=build/rover-near-taut/motion.csv
```

The rover holds at 2.30, 2.42 and 2.44 m from the anchor for eight simulated
seconds each, with fixed heading and a 0.03 m/s speed limit. Stop Gazebo
after the recorder finishes. In MATLAB, from the repository root, run
`addpath('MATLAB'); evaluate_rover_near_taut('build/rover-near-taut')`.
It compares the last three seconds of each hold with the catenary
prediction. Outputs include `angle_comparison.png` and
`plateau_metrics.csv` under `build/rover-near-taut/matlab`.
The elevation diagnostic also exports `elevation_by_phase.csv`,
`elevation_by_angle.csv`, and `elevation_error_vs_angle.png`. It compares
the sensor with both the ideal endpoint tangent and an inward 0.08 m
arc-length secant of the same catenary, matching the terminal span
approximately. Treat remaining differences as simulation/model residuals,
not as independently measured sensor error.

### Floor-contact round trip and video archive

Test 2 uses the same asymmetric cable at fixed heading and `0.03 m/s`:
2.30, 2.00, 1.80, 1.70, 1.60, 1.70, 1.80, 2.00, and 2.30 m.
Each visit has an eight-second hold. The contact CSV contains actual
Gazebo segment-floor collision events, not a threshold on cable height.
Compare the sensor to the terminal-link orientation during contact;
the free catenary is not a physical reference in that regime.

With the ROS 2 Humble environment and the rebuilt overlay sourced, on an
X11 display with FFmpeg and xwininfo, run:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
stamp=$(date +%Y%m%d_%H%M%S)
python3 src/drone_sim/scripts/record_rover_experiment.py "results/rover-campaign/near_taut_$stamp" near_taut
python3 src/drone_sim/scripts/record_rover_experiment.py "results/rover-campaign/floor_contact_$stamp" floor_contact
python3 src/drone_sim/scripts/record_rover_experiment.py "results/rover-campaign/ellipse_$stamp" ellipse
```

The recorder saves `experiment.mp4` and the simulation-time CSVs beside it.
Run `MATLAB/test1_near_taut.m`, `MATLAB/test2_floor_contact.m`,
`MATLAB/test3_ellipse.m`, or `MATLAB/test_orbits.m` directly in the MATLAB
desktop to open the archived plots.
The individual `MATLAB/test_orbit_*.m` scripts each open one orbit.
These entry scripts read the archived runs under `results/rover-campaign`,
where recordings, input CSVs, and plots are kept outside the build tree.
To analyze a new recording, add `MATLAB` to the MATLAB path and pass its
output directory to `evaluate_rover_near_taut`,
`evaluate_rover_floor_contact`, or `evaluate_rover_ellipse`.

In the recorded Test 2 run, contact was first observed at a radius of
1.710 m on the way in and last observed at 1.708 m on the way out. Two
segments touched at the 1.60 m stop, where mean rover elevation was
76.92 degrees. The terminal-link comparison checks the simulated sensor
implementation; it does not independently validate the physical cable model.

### Test 3: ellipse with independently varying rover heading

One 80 s simulated lap uses 2.30 m and 1.95 m semi-axes, with the yaw
reference oscillating between -60 and +60 degrees, independently of the
direction of travel. The vehicle holds the final pose for three seconds.
The 1 m mast and 32-link, 2.56 m tether are unchanged. The 1.95 m minimum
radius is outside the contact range observed in Test 2; physical contact
monitoring stays enabled to verify that assumption during motion.
The MATLAB analysis reports trajectory and heading tracking, terminal-vector
agreement, and residuals against the free catenary in the sensor frames.
The latter are model residuals, not independently measured sensor errors.

The recorded run completed all 360 degrees without segment-floor contact.
The minimum estimated clearance was 0.122 m. Position and yaw tracking RMS
were 0.48 mm and 0.0066 degrees. Across 2,772 synchronized samples during
the test, free-catenary elevation RMS differences were 1.38 degrees at the
anchor and 0.57 degrees at the rover. The archive is
`results/rover-campaign/ellipse`.

The fixed anchor, articulated cable, chassis, and wheels form a single
joint tree. Spherical joints at the two mast heads allow the cable to
swing without imposing alignment. The mast graphics add no collisions.
The two instances of the virtual angle sensor draw their RGB reference
frames and yellow local direction arrows when the GUI is enabled.

From a second terminal with the same environment sourced:

```bash
ros2 topic echo --qos-reliability best_effort /tether/anchor/angles_sensor_deg
ros2 topic echo --qos-reliability best_effort /tether/rover/angles_sensor_deg
```

Read `vector.x` for azimuth in degrees and `vector.y` for positive-down
elevation. There is one sensor instance per mast. In a second terminal with
ROS 2 and the overlay sourced, start the recorder before launching Gazebo:

```bash
python3 src/drone_sim/scripts/check_rover_tether.py \
  build/rover-tether-assessment/measurements.csv --duration 112
```

The recorder joins the rover's world pose, both mast transforms and the
four angle readings by simulation timestamp. It also logs the angle
residuals against the first/last link axes as a sensor cross-check.
The default duration covers one lap at the default tethered settings;
increase it for slower or longer runs, or use Ctrl+C to keep a partial log.

From the repository root, run the MATLAB comparison:

```bash
matlab -batch "addpath('MATLAB'); evaluate_rover_tether('build/rover-tether-assessment/measurements.csv')"
```

The MATLAB analysis solves a free-hanging, uniform, inextensible catenary
from the measured mast positions and nominal cable length. It projects
each inward tangent into its own mast frame using the recorded quaternion,
wraps azimuth residuals to [-180, 180) degrees, and writes per-sample
comparisons, bias/RMS/maximum error, and plots under
`build/rover-tether-assessment/matlab`. The ideal curve is a quasi-static
reference, not a fit to the measured angles. Vertical or impossible
geometry, and a predicted catenary crossing the floor, are flagged rather
than included in the error statistics.

In the 3,314-sample assessment run, RMS catenary residuals were
0.051/0.828 degrees (anchor azimuth/elevation) and 0.058/0.747 degrees
(rover azimuth/elevation). All four channels agreed with the independent
terminal-link orientation cross-check to within 0.001 degrees.

A headless Garden run of the default orbit completed one lap in 108.3 s
of simulated time (including settling). Maximum radius error was 0.88 mm,
and maximum yaw error was under 0.001 degrees. Across 3,304 matched
samples, both azimuths agreed with their terminal link axes to within
0.001 degrees; the difference from the straight-line bearing reached
0.43 degrees. The sampled lower estimate of cable clearance was 0.197 m.
Local evidence is in `build/rover-tether-validation`. This run validates
azimuth in the simulated geometry, not physical sensor accuracy or
elevation over a range of mast heights.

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
