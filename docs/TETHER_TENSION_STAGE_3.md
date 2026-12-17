# Tether tension calibration: horizontal drop

The cable and 100 g proof mass from [Stage 2](TETHER_TENSION_STAGE_2.md)
start at rest. The proof mass is at (2.555, 0, 3.0) m, to the right of the
support, at the three-o'clock position. The 2.56 m cable has 5 mm of
geometric slack. Its initial shape bows slightly downward to fit the
link lengths. Running the unpaused world releases the mass under gravity
without a latch, external impulse, or motion controller.

## Check damping before dropping

The existing universal joints retain `axis/dynamics/damping` and
`axis2/dynamics/damping` of 0.002 N m s/rad. A nearly rigid swing can
still persist with those dampers, because the original top ball joint
does not directly damp it. This test uses a revolute pivot about world Y
at the top, with a configurable viscous coefficient. It constrains the
initial swing plane at the pivot. The final drop also increases the
internal joint damping for this test only.
This bench configuration is not a change to the rover/drone tether.

Run a small-angle release with zero and positive pivot damping while
keeping the internal damping, mass, geometry and solver unchanged.
Compare the absolute swing peaks in `poses.csv` (column `swing_deg`).
The preflight runs with zero and 0.30 N m s/rad gave 2.00 and 1.79
degrees, respectively, over the final two seconds. The 90-degree trial
at 0.30 completed without contact, but still swung up to 54.5 degrees
in the last five seconds, so that value did not meet the settling check.
Increasing only pivot damping to 2.0 did not help (59.9 degrees).
With pivot damping restored to 0.30 and internal damping set to 0.05,
the 2-degree preflight decayed to 1.68 degrees in the last five seconds,
versus 2.04 degrees with zero pivot damping and the original internal
damping. The 90-degree repeat with these coefficients and a 45 s window
reached 32.6 degrees in the last five seconds, so the recording was
extended to 100 s to capture the slower part of the decay.

## Run and inspect

```bash
cd /home/lima/codes/ic/drone-cabo
out="build/tether-tension/drop_$(date +%Y%m%d_%H%M%S)"
script=src/drone_sim/scripts/hanging_tether_tension.py

python3 "$script" "$out/damping_off" --proof-mass-kg 0.10 --tilt-deg 2 --pivot-damping 0 --without-sensors
python3 "$script" "$out/damping_on" --proof-mass-kg 0.10 --tilt-deg 2 \
  --pivot-damping 0.30 --internal-damping 0.05 --without-sensors

python3 "$script" "$out/drop_90" --proof-mass-kg 0.10 --tilt-deg 90 \
  --pivot-damping 0.30 --internal-damping 0.05 --duration 100
gz sim --force-version 7 "$out/drop_90/world.sdf"
```

The GUI opens paused so the initial configuration can be inspected.
Newly generated worlds show Play in the upper-left corner of the 3D view.
For a world already open without the button, release it in another
terminal on the same Gazebo partition:

```bash
gz service --force-version 12 -s /world/hanging_tether/control \
  --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean \
  --timeout 3000 --req 'pause: false'
```

The drop requires positive pivot damping. The three wrench sensors publish at 250 Hz in the
drop (50 Hz in the other tests). Keep the raw force and moment, axial
and transverse force, and simulation timestamps from each CSV. The
upper axial force is projected against the first span direction from
the nearest pose sample (within 20 ms). Peak values are sampled values,
not a guarantee of the continuous-time peak.
The positions in `poses.csv` are relative to the fixed cable model
origin at (0, 0, 3.0) m. The column `swing_deg` describes the line from
the support to the proof mass, not the tangent of the first cable span.

The checks require starting near horizontal, staying above the floor,
keeping the mass attached, and a swing of less than 15 degrees over the
final five seconds. The static load references are 1.984866 N at the top
and 0.980665 N at the mass; they are **not** expected during the fall.

From MATLAB, use `run('MATLAB/test_tension_drop.m')` for the saved run
or `addpath('MATLAB'); plot_tension_drop(runDir)` for a new recording.
For a fresh recording, set `runDir` to its `drop_90` output directory.

## Repeat with the upper angle sensor

The same reusable ROS 2 node used on the rover is mounted on the stationary
`tether_root` with zero offset and observes `segment_1 -> segment_2`.
It reports elevation from horizontal, positive down (0 degrees horizontal,
90 degrees straight down). This local angle differs from the inclination
of the line from the pivot to the mass when the cable bends. In particular,
the two endpoints start at the same height, but the first span slopes down
because of the initial slack. No SDF joint or physical parameter changes
when adding this sensor.

To record a fresh run with forces and angles:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
out="build/tether-tension/drop_angle_$(date +%Y%m%d_%H%M%S)"
python3 src/drone_sim/scripts/hanging_tether_tension.py "$out" \
  --proof-mass-kg 0.10 --tilt-deg 90 --pivot-damping 0.30 \
  --internal-damping 0.05 --duration 100 --upper-angle
```

The runner records the published angle at the original pose timestamp.
`upper_angles.csv` includes measured elevation, the independent +X axis
of the first link, and the support-to-mass line elevation, all on the same
rows. The wrench CSVs keep their own timestamps in the same simulation
time base. Azimuth can be undefined near vertical; elevation remains valid.
From MATLAB, `plot_tension_drop(runDir)` uses `upper_angles.csv` when present.

To see the already generated world and angle markers live, open the world
in one terminal and press Play after starting the two nodes below. Source
the overlay in each ROS terminal. Use the same default Gazebo partition
and ROS domain in all terminals.

```bash
gz sim --force-version 7 "$out/world.sdf"
```

```bash
ros2 run drone_sim garden_pose_bridge --ros-args -p pose_topic:=/world/hanging_tether/pose/info
```

```bash
ros2 run drone_sim tether_angle_sensor --config "$out/upper_angle_sensor.json" --markers
```

Set `out` to the output directory you passed to the runner (or
`build/tether-tension/stage3/drop_90_with_angle` for the saved run).
For a visual-only run, generate the world and config with the same runner
arguments plus `--generate-only`. In another sourced terminal, use
`ros2 topic echo --qos-reliability best_effort /tether/hanging_upper/angles_sensor_deg`
and read `vector.y`.

## Observed results

The 100 s run passed the fixture checks. The first measured angle was
89.96 degrees and the greatest absolute swing in the final five seconds
was 10.19 degrees. The load stayed attached and at least 0.405 m above
the floor. RTF was 0.981. Sampled peak axial loads were 6.347 N at
2.608 s (upper) and 4.110 N at 2.336 s (proof-mass joint). Over the final
five seconds the respective means were 1.990 and 0.992 N. The load was
still oscillating, so these means are not a static calibration.
Local results and trial comparisons are in `build/tether-tension/stage3`.

The repeat with the upper angle sensor passed with an identical world
SDF. It recorded 2,951 matched angle samples from 0.018 to 99.984 s,
with a maximum gap of 36 ms. Initial local elevation was 6.05 degrees
versus 0.04 degrees for the support-to-mass line. Local elevation
reached 89.99 degrees. The maximum difference relative to the first
link's independent orientation calculation was 0.00034 degrees; the
maximum local-versus-chord difference was 73.91 degrees. The upper and
lower sampled axial peaks remained 6.35 and 4.11 N, with RTF 0.983.
The repeat is archived in `build/tether-tension/stage3/drop_90_with_angle`.

## Why the first link moves less

Only `tether_root` is fixed to the world. `segment_1` can rotate about
the mast's Y axis but its origin cannot translate. `segment_2` translates
with the tip of the first span and rotates at its own universal joint.
The mast has no collision geometry. In the reference drop, the top pivot
has six times the damping coefficient of the first internal joint
(0.30 vs. 0.05 N m s/rad).

A 10 s simulation pair without force instrumentation changed only the
pivot damping. At about 0.59 s, the first and second links were at
16.5 and 42.2 degrees down from +X with the original 0.30 coefficient,
versus 38.2 and 49.7 degrees with the 0.05 coefficient. The first link's
origin stayed fixed in both tests. These signed angles in the XZ plane can
exceed 90 degrees and are not the sensor's elevation convention.
The new `first_link_xz_angle_deg` and `second_link_xz_angle_deg` columns
in `poses.csv` record both orientations. The comparison traces are in
`build/tether-tension/stage3/pivot_diagnosis`.

To visualize the equal-coefficient case, launch the generated
`build/tether-tension/stage3/pivot_equal_gui/world.sdf` or regenerate with
the drop arguments above, substituting `--pivot-damping 0.05` and adding
`--generate-only`.

## Instrumented repeat with equal damping

From the repository root, use the same mass, initial geometry, duration
and sensors as in the 100 s reference, but set the pivot damping to
0.05 N m s/rad, matching the internal joints:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
out="build/tether-tension/drop_equal_$(date +%Y%m%d_%H%M%S)"
python3 src/drone_sim/scripts/hanging_tether_tension.py "$out" \
  --proof-mass-kg 0.10 --tilt-deg 90 --pivot-damping 0.05 \
  --internal-damping 0.05 --duration 100 --upper-angle
```

Run `gz sim --force-version 7 "$out/world.sdf"` to inspect the same
configuration and press Play to release the mass. To plot a new recording,
add `MATLAB` to the MATLAB path and pass the output directory to
`plot_tension_drop(runDir)`.

The instrumented repeat completed 100 s without ground contact or
attachment drift. It logged 2,945 upper angle samples; the maximum
error versus the first link orientation was 0.00021 degrees. Compared
with the reference, the maximum local-versus-chord difference dropped
from 73.91 to 40.84 degrees, but peak loads increased from 6.35 to
7.03 N at the top (2.668 s) and from 4.11 to 4.52 N at the mass
(2.380 s). The maximum swing over the final five seconds was 18.95
degrees versus 10.19 degrees in the reference. Thus the reduced pivot
damping did not meet the existing 15-degree settling check in 100 s,
although all other checks passed and RTF remained 0.987.
The CSVs, plot and summary are in
`build/tether-tension/stage3/drop_90_equal_damping`.
