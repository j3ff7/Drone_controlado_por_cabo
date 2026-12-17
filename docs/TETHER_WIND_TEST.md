# Cable-only wind pulse

The 2.56 m cable (32 links, 102.4 g) and 100 g proof mass start
vertically at rest under the bench mast. The top pivot damping is
0.30 N m s/rad; internal joint damping is 0.05 N m s/rad. The
Gazebo Garden WindEffects system applies wind force only to the 32
segments. The proof mass is still dynamic but never receives direct
wind force, so its deflection comes from the cable. The rover, drone
and their angle sensors are not changed.

| Nominal simulation time | Phase |
| --- | --- |
| 0 to 6 s | Calm, zero initial wind |
| 6 to 36 s | 4 m/s commanded along world +X, rise time 0.25 s |
| 36 to 110 s | Wind force disabled; motion continues under gravity and joint damping |

The runner sends each transition at the first received world statistics
sample after the target time and verifies it using the plugin's
`wind_info` service. `wind_commands.csv` records the trigger times
and acknowledged settings, not a continuous wind-speed measurement.
With the plugin's unit force scale, the stationary cable's expected
horizontal wind force is `0.1024 kg × 4 m/s × 1/s = 0.4096 N`. This is a
consistency check against the **native Gazebo approximation**, not a
calibrated aerodynamic drag estimate for a cylindrical cable.
[WindEffects implementation in Garden](https://github.com/gazebosim/gz-sim/blob/gz-sim7/src/systems/wind_effects/WindEffects.cc).

## Run

In a graphical terminal, from the project root:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
out="build/tether-tension/wind_$(date +%Y%m%d_%H%M%S)"
python3 src/drone_sim/scripts/hanging_tether_wind.py "$out" --gui
```

Without `--gui`, the same experiment runs headless. With `--gui`, the
window follows the recording and closes when it finishes. The runner starts
and switches phases automatically. No PX4 or separately launched bridge is
needed. The generated world starts with zero wind, so opening its SDF alone
does not reproduce the timed pulse.

The output contains `poses.csv` (including mass X), the three
`*_wrench.csv` files, `upper_angles.csv` (local sensor azimuth and
elevation), `wind_commands.csv`, and `summary.json`. The summary
compares the last five seconds of each phase. The upper sensor stays
fixed to the mast; its local elevation is measured from horizontal,
positive down. Azimuth near vertical is undefined and can be NaN.

To generate the plot for the run just recorded:

```bash
matlab -batch "addpath('MATLAB'); plot_tether_wind('$out',false)"
```

To open the archived experiment in MATLAB:

```matlab
run('/home/lima/codes/ic/drone-cabo/MATLAB/test_tether_wind.m')
```

## Results

The archived run at `build/tether-tension/wind_cable_only` passed.
The wind commands were acknowledged at trigger times 6.013 s and 36.014 s.
The sphere stayed attached and 0.405 m or more above the floor.

| Mean over final 5 s of each phase | Calm | Wind | Recovery |
| --- | ---: | ---: | ---: |
| Mass X (m) | 0.000 | 0.321 | 0.012 |
| Upper elevation (deg) | 90.00 | 78.43 | 89.76 |
| Upper axial force (N) | 1.9849 | 2.0267 | 1.9850 |
| Lower axial force (N) | 0.9807 | 0.9806 | 0.9810 |

The upper horizontal force averaged 0.40962 N under wind, consistent
with 0.40960 N from the plugin approximation. Maximum lateral displacement
over the full run was 0.549 m. Peak residual displacement in the last
five seconds was 0.074 m, so this is recovery toward equilibrium, not
complete rest. The 3,286 angle samples agreed with the first link's
orientation to within 0.00072 degrees. RTF was 0.971.
