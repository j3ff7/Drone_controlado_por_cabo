# Tether tension calibration: proof mass

This test uses the [Stage 1 fixture](TETHER_TENSION_STAGE_1.md) and the
same 32-link cable (2.56 m, 102.4 g). A 100 g sphere replaces the
generator's stock tip adapter. Its center is at the cable endpoint and it
is connected to the last link by a ball joint. The proof mass stays
clear of the floor (nominal clearance at its lowest point: 0.405 m).
No vehicle or virtual angle sensor changes are needed.

## Expected loads

At vertical equilibrium with gravity of 9.80665 m/s²:

| Gazebo Transport topic | Joint | Load | Expected |
| --- | --- | --- | ---: |
| `/tether/hanging/upper/wrench` | `joint_1` | Cable + proof mass | 1.98486596 N |
| `/tether/hanging/lower/wrench` | `tip_joint` | Proof mass only | 0.98066500 N |
| `/tether/hanging/inboard/wrench` | `joint_32` | Last link + proof mass | 1.01204628 N |

The lower sensor reads child-on-parent force (mass on the last link)
in the last link's frame, and the runner uses its +X component, along
the cable. All three sensors are passive and run at 50 Hz. The difference
between upper and lower axial forces should equal the cable weight,
1.00420096 N. The intermediate sensor is a cross-check, not the lower
endpoint measurement.

## Run and inspect

From the repository root, run the following in one terminal. No PX4 or
ROS bridge is needed. Each run saves raw force, moment and axial force in
the three wrench CSVs (instrumented runs only), cable poses, a Gazebo log,
and a JSON summary with checks and RTF.

```bash
cd /home/lima/codes/ic/drone-cabo
out="build/tether-tension/proof_$(date +%Y%m%d_%H%M%S)"
script=src/drone_sim/scripts/hanging_tether_tension.py

python3 "$script" "$out/vertical_off" --proof-mass-kg 0.10 --without-sensors
python3 "$script" "$out/vertical_on" --proof-mass-kg 0.10 --compare-against "$out/vertical_off"
python3 "$script" "$out/tilt_off" --proof-mass-kg 0.10 --tilt-deg 2 --without-sensors
python3 "$script" "$out/tilt_on" --proof-mass-kg 0.10 --tilt-deg 2 --compare-against "$out/tilt_off"
```

To visualize the vertical run afterward:

```bash
gz sim --force-version 7 -r "$out/vertical_on/world.sdf"
```

The vertical case checks static axial loads and their upper-minus-lower
difference to within 1%. The 2-degree release compares the same moving
cable with and without instrumentation, requiring tip traces to agree
to within 1 mm. Both cases also check that the support stays fixed and
that the mass stays above the floor.

## Observed results

In Gazebo Garden/DART, all four runs completed 12 simulated seconds.
The vertical mean over 251 samples was 1.98486596 N at the top,
0.98066500 N at the proof mass, and 1.01204628 N at the final internal
joint. The difference between the top and bottom was 1.00420096 N.
The support did not drift and the proof mass stayed 0.405 m above the floor.

The vertical tip traces agreed at all overlapping samples. The greatest
tip difference for the 2-degree release was 0.0098 mm, including
resampling. RTF without/with sensors was 0.984/0.987 (vertical) and
0.988/0.986 (tilted). This shows no observed loss of numerical stability
in this fixture; it does not yet validate the instrumentation in flight.
Local results are in `build/tether-tension/stage2`.
