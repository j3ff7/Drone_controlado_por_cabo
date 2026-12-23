"""Record synchronized rover and tether sensor data for catenary assessment."""

import argparse
from collections import OrderedDict
import csv
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Vector3Stamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

from drone_sim.rover_tether_world import LINK_LENGTH_M, TETHER_CASES
from drone_sim.tether_geometry_capture import GeometryRecorder


POSE_TOPIC = "/world/rover_orbit/pose/info"
SENSOR_FRAMES = {
    "anchor": "orbit_anchor_tether_sensor",
    "rover": "orbit_rover_tether_sensor",
}
FIELDS = (
    "sim_s", "sim_time_ns", "tether_length_m",
    "rover_x_m", "rover_y_m", "rover_yaw_deg", "bearing_deg",
    "anchor_az_deg", "anchor_el_deg", "rover_az_deg", "rover_el_deg",
    *(f"{end}_mount_{field}" for end in SENSOR_FRAMES
      for field in ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")),
    "anchor_link_az_deg", "anchor_link_el_deg", "anchor_error_deg", "anchor_el_link_error_deg",
    "rover_link_az_deg", "rover_link_el_deg", "rover_error_deg", "rover_el_link_error_deg",
    "anchor_vs_radial_deg", "rover_vs_radial_deg", "clearance_lower_bound_m",
    "anchor_gap_m", "rover_gap_m",
)


def stamp_ns(header):
    return 10**9 * header.stamp.sec + header.stamp.nanosec


def difference(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def apply_rotation(q, point, inverse=False):
    """Rotate using an explicit rotation matrix, independent of the sensor code."""
    n = math.hypot(q.x, q.y, q.z, q.w)
    x, y, z, w = q.x / n, q.y / n, q.z / n, q.w / n
    if inverse:
        x, y, z = -x, -y, -z
    matrix = (
        (1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)),
        (2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)),
        (2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)),
    )
    return tuple(sum(a*b for a, b in zip(row, point)) for row in matrix)


def vector_xyz(vector):
    return vector.x, vector.y, vector.z


def azimuth(vector):
    return math.degrees(math.atan2(vector[1], vector[0]))


def angles(vector):
    horizontal = math.hypot(*vector[:2])
    return (azimuth(vector) if horizontal > 1e-6 else math.nan,
            math.degrees(math.atan2(-vector[2], horizontal)))


def measure(poses, anchor, rover, mounts, rod_axes=None):
    chassis = poses["orbit_rover"]
    position = vector_xyz(chassis.translation)
    last = max((key for key in poses if key.startswith("segment_")),
               key=lambda key: int(key.removeprefix("segment_")))
    link_angles = {}
    mount_values = []
    for end, link, sign in (("anchor", "segment_1", 1), ("rover", last, -1)):
        mount = mounts[end]
        mount_values.extend((*vector_xyz(mount.translation), mount.rotation.x,
                             mount.rotation.y, mount.rotation.z, mount.rotation.w))
        rod_axis = rod_axes[link] if rod_axes is not None else (1, 0, 0)
        axis = apply_rotation(poses[link].rotation, tuple(sign*v for v in rod_axis))
        world_axis = apply_rotation(chassis.rotation, axis)
        link_angles[end] = angles(apply_rotation(mount.rotation, world_axis, inverse=True))
    anchor_az, anchor_el = link_angles["anchor"]
    rover_az, rover_el = link_angles["rover"]
    yaw = azimuth(apply_rotation(chassis.rotation, (1, 0, 0)))
    anchor_mount = vector_xyz(mounts["anchor"].translation)
    rover_mount = vector_xyz(mounts["rover"].translation)
    bearing = azimuth(tuple(b-a for a, b in zip(anchor_mount, rover_mount)))
    vertices = [poses["tether_root"], poses["tether_tip"], *(
        pose for key, pose in poses.items() if key.startswith("segment_")
    )]
    clearance = position[2] + min(
        apply_rotation(chassis.rotation, vector_xyz(pose.translation))[2]
        for pose in vertices
    ) - 0.003
    anchor_offset = apply_rotation(
        chassis.rotation, vector_xyz(poses["tether_root"].translation),
    )
    anchor_gap = math.dist(
        tuple(a+b for a, b in zip(position, anchor_offset)), anchor_mount,
    )
    tip_offset = apply_rotation(chassis.rotation, vector_xyz(poses["tether_tip"].translation))
    rover_gap = math.dist(tuple(a+b for a, b in zip(position, tip_offset)), rover_mount)
    return (
        *position[:2], yaw, bearing, anchor.x, anchor.y, rover.x, rover.y, *mount_values,
        anchor_az, anchor_el, difference(anchor.x, anchor_az), anchor.y - anchor_el,
        rover_az, rover_el, difference(rover.x, rover_az), rover.y - rover_el,
        difference(anchor.x, bearing),
        difference(rover.x, bearing + 180 - yaw), clearance, anchor_gap, rover_gap,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--duration", type=float, default=112.0, help="Simulated seconds.")
    parser.add_argument("--startup-timeout", type=float, default=45.0, help="Wall seconds.")
    parser.add_argument("--tether-case", choices=TETHER_CASES, default="symmetric")
    parser.add_argument("--tether-links", type=int)
    parser.add_argument("--rod-axes", type=Path)
    parser.add_argument("--geometry-csv", type=Path,
                        help="Also record world link origins at up to 10 Hz.")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be positive and finite.")
    if not math.isfinite(args.startup_timeout) or args.startup_timeout <= 0:
        parser.error("--startup-timeout must be positive and finite.")
    rclpy.init()
    node = rclpy.create_node("check_rover_tether")
    _, link_count = TETHER_CASES[args.tether_case]
    tether_length = link_count * LINK_LENGTH_M
    if args.tether_links is not None:
        link_count = args.tether_links
    expected_segments = {f"segment_{i}" for i in range(1, link_count + 1)}
    rod_axes = None
    pending = OrderedDict()
    start = latest_stamp = None
    count = 0
    wall = time.monotonic()

    def receive(stamp, key, value):
        nonlocal start, latest_stamp, wall, count, rod_axes
        sample = pending.setdefault(stamp, {})
        sample[key] = value
        if len(pending) > 150:
            pending.popitem(last=False)
        if len(sample) != 4:
            return
        pending.pop(stamp, None)
        required_poses = {"orbit_rover", "tether_root", "tether_tip", "segment_1", "segment_2"}
        if not required_poses <= sample["poses"].keys():
            return
        segments = {key for key in sample["poses"] if key.startswith("segment_")}
        if segments != expected_segments:
            raise RuntimeError(f"Live chain does not match --tether-case {args.tether_case}.")
        if latest_stamp is not None and stamp <= latest_stamp:
            return
        if args.rod_axes is not None and rod_axes is None:
            rod_axes = json.loads(args.rod_axes.read_text())
        if start is None:
            start = stamp
        writer.writerow(((stamp - start) * 1e-9, stamp, tether_length, *measure(
            sample["poses"], sample["anchor"], sample["rover"], sample["mounts"], rod_axes,
        )))
        geometry.record(stamp, (stamp - start) * 1e-9, sample["poses"], "orbit_rover")
        latest_stamp = stamp
        count += 1
        wall = time.monotonic()

    def poses_callback(message):
        if message.transforms:
            receive(stamp_ns(message.transforms[0].header), "poses", {
                item.child_frame_id: item.transform for item in message.transforms
            })

    node.create_subscription(TFMessage, POSE_TOPIC, poses_callback, qos_profile_sensor_data)

    def mounts_callback(message):
        by_frame = {
            item.child_frame_id: item for item in message.transforms
            if item.header.frame_id == "world"
        }
        if set(SENSOR_FRAMES.values()) <= by_frame.keys():
            stamp = stamp_ns(by_frame[SENSOR_FRAMES["anchor"]].header)
            if all(stamp_ns(by_frame[frame].header) == stamp for frame in SENSOR_FRAMES.values()):
                receive(stamp, "mounts", {
                    end: by_frame[frame].transform for end, frame in SENSOR_FRAMES.items()
                })

    node.create_subscription(TFMessage, "/tf", mounts_callback, qos_profile_sensor_data)
    for end, frame in SENSOR_FRAMES.items():
        def angle_callback(message, end=end, frame=frame):
            if message.header.frame_id == frame:
                receive(stamp_ns(message.header), end, message.vector)

        node.create_subscription(
            Vector3Stamped, f"/tether/{end}/angles_sensor_deg", angle_callback,
            qos_profile_sensor_data,
        )
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", newline="", buffering=1) as handle, \
                GeometryRecorder(args.geometry_csv) as geometry:
            writer = csv.writer(handle)
            writer.writerow(FIELDS)
            while rclpy.ok() and (start is None or (latest_stamp - start) * 1e-9 < args.duration):
                timeout = args.startup_timeout if start is None else 10.0
                if time.monotonic() - wall > timeout:
                    raise RuntimeError(f"No synchronized samples for {timeout:g} wall seconds.")
                rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        print(f"Recorded {count} synchronized samples in {args.output}.")


if __name__ == "__main__":
    main()
