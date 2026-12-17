# Tether tension calibration: free hanging end

This standalone Gazebo Garden/DART test hangs the 2.56 m tether (32 links
of 0.08 m, 3.2 g per link) at 3.00 m under an inverted-L fixture.
The fixture has no collisions and the bottom is about 0.44 m above the
floor. The robot, angular sensor and their launch files are unchanged.
There is no test mass in this stage.

## Expected loads

| Location | Quantity | Expected in vertical equilibrium |
| --- | --- | ---: |
| Upper cable joint, `joint_1` | Weight of the 32 downstream links (102.4 g) | 1.00420096 N |
| One link above the bottom, `joint_32` | Weight of the final link (3.2 g) | 0.03138128 N |
| Physical free end, beyond the last link | No attached body or external load | 0 N |

The bottom value is a boundary condition, not a sensor reading: there is
no joint at the physical free end. The generator's default 5 g tip adapter
is removed only in this test, otherwise it would act as a proof mass.
The 20 g root mount is supported directly by the world; its weight is
not transmitted through `joint_1`. With gravity set to 9.80665 m/s²,
the expected loads are computed from the generated SDF inertial masses.

Both sensors use the existing joints at 50 Hz, reading child-on-parent
force. The runner projects this force onto the downstream direction of the
local cable, without taking an absolute value or clipping negative values.
At the top it uses the first two link origins in the fixed root frame
(the nearest simulated pose stamp within 20 ms); at `joint_32` it uses
the last link's +X axis and expresses the force in that same frame.
Raw force and moment components and the transverse force norm are
also kept. The raw wrench topics are native Gazebo Transport:

- `/tether/hanging/upper/wrench`
- `/tether/hanging/inboard/wrench`

## Run the bench test

From the repository root, run the following in one terminal. Use a new
output directory on every run. No PX4, ROS bridge, GUI or rebuild is
required for the recorded measurements.

```bash
cd /home/lima/codes/ic/drone-cabo
out="build/tether-tension/run_$(date +%Y%m%d_%H%M%S)"
script=src/drone_sim/scripts/hanging_tether_tension.py

python3 "$script" "$out/vertical_off" --without-sensors
python3 "$script" "$out/vertical_on" --compare-against "$out/vertical_off"
python3 "$script" "$out/tilt_off" --without-sensors --tilt-deg 2
python3 "$script" "$out/tilt_on" --tilt-deg 2 --compare-against "$out/tilt_off"
```

The vertical test checks both measured axial forces against the expected
weights (within 1%, with low transverse force and variation). The
2-degree release tests the same model under motion, without assuming it
is static. Each run records 12 simulated seconds by default. A paired
comparison checks for a maximum tip difference under 1 mm at matched
simulated times. The support must remain fixed to within 0.1 mm and the
tip must remain above the floor. RTF is reported, not used as a universal
pass threshold. Read `summary.json`, `poses.csv`, `gazebo.log`, and
`upper_wrench.csv` / `inboard_wrench.csv` in the output directory.

To inspect the fixture in the GUI after the run:

```bash
gz sim --force-version 7 -r "$out/vertical_on/world.sdf"
```

From another terminal on the same default Gazebo partition, inspect raw
samples while that GUI run is open:

```bash
gz topic --force-version 12 -e -n 1 -t /tether/hanging/upper/wrench
gz topic --force-version 12 -e -n 1 -t /tether/hanging/inboard/wrench
```

This stage does not add a proof mass or alter the rover/drone scenarios.

## Verification

The vertical case measured 1.00420096 N at the top and 0.03138128 N at
the final internal joint (251 steady-state samples per sensor). The
vertical tip traces agreed exactly at overlapping sampled times.
For the 2-degree release they differed by up to 0.031 mm, including
pose resampling; the support did not drift and the cable stayed off the
floor. DART completed all four 12 s runs. The measured vertical RTF
was 0.984 off / 0.981 on; for the tilt case it was 0.982 off / 0.934 on,
with an independent preliminary run at 0.988 off / 0.981 on. These
short runs show no numerical instability, but do not isolate a
repeatable instrumentation cost. Local evidence is in
`build/tether-tension/stage1`.
