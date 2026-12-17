# Integrate a Virtual Tether Angle Sensor

The sensor is a reusable ROS 2 node, not a Gazebo joint or an SDF
`<sensor>` element. It reads the local direction of a cable that is already
mounted in the simulation. It adds no mass, collisions, or forces and does
not attach the cable. One node can publish one sensor or several, with one
entry per mount in a JSON configuration.

## 1. Prepare the robot and the pose stream

1. In the robot's SDF, attach the cable mechanically as required by the
   scenario. Choose a frame rigidly attached **to the robot** at the attachment:
   an existing mount link or the chassis/model frame plus an offset. Do not
   mount the virtual sensor frame on a freely swinging cable segment.
2. Identify two distinct points close to the endpoint, ordered from the
   attachment **into the cable**. For example, use the endpoint link origin
   and the last segment origin, or the centers of the two closest segments.
   Check the actual link origins in SDF. Reversing the points reverses the
   vector. Using the opposite endpoint measures the full cable chord instead.
3. Enable `gz::sim::systems::SceneBroadcaster` in the world (see
   [rover_orbit.sdf](../src/drone_sim/worlds/rover_orbit.sdf)). On the
   Humble/Garden setup, run the project's pose adapter once:

   ```bash
   ros2 run drone_sim garden_pose_bridge --ros-args -p pose_topic:=/world/rover_orbit/pose/info
   ```

   For another world, replace `rover_orbit` with the SDF world name and use the
   same topic in JSON. Do not run this adapter again if the launch already
   starts it. The sensor expects a `TFMessage` batch on that topic, with Gazebo
   entity names in `child_frame_id`, a shared simulation timestamp, **model
   poses in world coordinates and link poses relative to their owning
   models**. Do not substitute ordinary `/tf` or a stream of world-frame link
   poses. Mount and span points must be present in the same batch. Prefer
   scoped link names (`model::link`) in the stream when models share link names;
   unscoped names must be unique.

## 2. Configure the mount and the cable span

Save this single-sensor example as `/tmp/rover_mast_sensor.json`. It uses the
existing **symmetric** rover setup, whose attachment is 0.50 m above the
rover model origin. It uses distinct topic and TF names so it can run
alongside the built-in sensors during the check below.

```json
{
  "pose_topic": "/world/rover_orbit/pose/info",
  "world_frame": "world",
  "axis_length_m": 0.19,
  "arrow_length_m": 0.24,
  "sensors": [
    {
      "name": "rover_mast",
      "frame_id": "rover_mast_tether_sensor",
      "mount": {"model": "orbit_rover"},
      "mount_xyz_m": [0.0, 0.0, 0.50],
      "mount_rpy_deg": [0.0, 0.0, 0.0],
      "direction_from": {"model": "orbit_rover", "link": "tether_tip"},
      "direction_to": {"model": "orbit_rover", "last_segment_prefix": "segment_"}
    }
  ]
}
```

| Field | Set it to |
| --- | --- |
| `mount` | `{"model":"..."}` for a model origin, or include `"link":"..."` for a rigid mount link. |
| `mount_xyz_m`, `mount_rpy_deg` | Sensor position and orientation relative to the mount, in meters and degrees. If the mount link is already at the sensor with the correct orientation, use zeros for both. |
| `direction_from`, `direction_to` | The two local span points. Each can select a model or a link. Use `last_segment_prefix` instead of `link` to select the highest numeric suffix of the cable model. The cable and the mount need not share the same model. |
| `name`, `frame_id` | Unique ROS topic suffix and TF child frame, respectively. Add another entry with a different name and frame for the other cable end. |

Use the actual model and link names from the pose stream. The mount offset
sets where the TF frame and markers are drawn; it does **not** change which
cable points are sampled. The mount orientation sets the local measurement
axes. The world-frame direction does not depend on this orientation.
Examples in the package:
[X500 and anchor](../src/drone_sim/tether_package/parameters/tether_angle_sensors.json)
and [rover and anchor](../src/drone_sim/tether_package/parameters/rover_tether_angle_sensors.json).
The asymmetric rover launch sets the height to 1.20 m when it generates its JSON.

## 3. Run and check the integration

On the existing Humble/Garden environment, run the commands below from
the repository root. Build only once if needed; source both environments
in **each** terminal. The rover example does not start or require PX4.

```bash
source /opt/ros/humble/setup.bash
colcon --log-base log/drone-sim build --base-paths src/drone_sim \
  --build-base build/drone-sim --install-base install/drone-sim \
  --symlink-install --packages-select drone_sim
source install/drone-sim/local_setup.bash
```

**Terminal 1:** start the existing stationary rover with cable. This launch
already includes the pose adapter and the built-in sensors.

```bash
ros2 launch drone_sim rover_orbit.launch.py tether:=true tether_case:=symmetric drive:=false
```

**Terminal 2:** run the independent sensor from the example JSON. Omit
`--markers` for a headless run. With markers enabled, Gazebo displays
the RGB axes (+X, +Y, +Z) and a yellow arrow pointing into the cable.

```bash
ros2 run drone_sim tether_angle_sensor --config /tmp/rover_mast_sensor.json --markers \
  --ros-args -r __node:=rover_mast_angle_sensor
```

**Terminal 3:** inspect the outputs. With the symmetric rover stationary on
world +X and its heading aligned to +X, rover azimuth should be near
`+180` or `-180` degrees and elevation should be positive. The custom and
built-in rover angles should agree; their topic and TF names differ.

```bash
ros2 topic echo --once --qos-reliability best_effort /tether/rover_mast/angles_sensor_deg
ros2 topic echo --once --qos-reliability best_effort /tether/rover/angles_sensor_deg
ros2 topic echo --once --qos-reliability best_effort /tether/rover_mast/direction_world
ros2 run tf2_ros tf2_echo world rover_mast_tether_sensor
```

Under `/tether/<name>/`, the node publishes unit vectors on `direction_sensor`
and `direction_world`, and `Vector3Stamped` angles on `angles_sensor_deg`
and `angles_world_deg`. For the angles, `vector.x` is
`atan2(t_y, t_x)` (azimuth from +X toward +Y), `vector.y` is
`atan2(-t_z, hypot(t_x, t_y))` (elevation positive toward -Z), both in
degrees, and `vector.z` is unused. Check `header.frame_id` before comparing
readings. A vertical vector has undefined azimuth (`NaN`).

**Quick checks:** If no angles appear, check that the world is running,
the pose topic is publishing and the node is not warning about a missing
mount or invalid span. If the heading looks wrong, check the mount axes
and that the yellow arrow points into the cable. If only the markers are
missing, check for `MarkerManager` in the Gazebo GUI; it is not required
for ROS output. To isolate the frame transform, change just the custom yaw
offset by +90 degrees, restart that node, and verify that its local azimuth
shifts by -90 degrees modulo 360 while its world vector stays the same.

For a permanent integration, add the pose adapter (if needed) and one
`tether_angle_sensor` node with `--config` to the robot's launch file;
see [the rover launch](../src/drone_sim/launch/rover_orbit.launch.py).
For the existing PX4 setup, pass the custom JSON with
`ros2 launch drone_sim start_post.launch.py angle_sensor_config:=/absolute/path/to/sensors.json`
instead of starting a duplicate node. This node is simulation-only:
a physical encoder or joystick requires its own calibrated hardware driver.
