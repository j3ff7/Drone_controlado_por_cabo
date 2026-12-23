"""Record both X500 tether angles and compare against the terminal link axes."""

import argparse
from bisect import bisect_left
from collections import OrderedDict
import csv
import json
import math
import os
from pathlib import Path
import shutil
import statistics
import time

from geometry_msgs.msg import Vector3Stamped, WrenchStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

from check_rover_tether import angles, apply_rotation, difference, stamp_ns, vector_xyz
from drone_sim.tether_geometry_capture import GeometryRecorder


MODEL = "x500_tethered"
POSE_TOPIC = "/world/default/pose/info"
FRAMES = {"drone": "drone_tether_sensor", "anchor": "anchor_tether_sensor"}
WRENCH_TOPICS = {"drone": "/tether/root_wrench", "anchor": "/tether/tip_wrench"}
WRENCH_FIELDS = ("sim_time_ns", "fx_n", "fy_n", "fz_n", "force_norm_n")
WRENCH_ALIGNMENT_NS = 24_000_000
MIN_FLIGHT_HEIGHT_M = 0.20
HOVER_DURATION_S = 5.0
HOVER_MAX_EXCURSION_M = 0.15
HOVER_MAX_TILT_DEG = 10.0
END_FIELDS = ("az_deg", "el_deg", "ref_az_deg", "ref_el_deg", "az_error_deg", "el_error_deg",
              "vector_error_deg", "mount_x_m", "mount_y_m", "mount_z_m")
FIELDS = ("sim_s", "sim_time_ns", "x_m", "y_m", "z_m", "roll_deg", "pitch_deg",
          "yaw_deg", "endpoint_distance_m", "anchor_gap_m",
          *(f"{end}_{key}" for end in FRAMES for key in END_FIELDS),
          "tip_axis_x", "tip_axis_y", "tip_axis_z", "floor_clearance_lower_bound_m",
          *(f"{end}_world_{axis}" for end in FRAMES for axis in "xyz"))


def point(t):
    """Return the translation of a ROS transform."""
    return vector_xyz(t.translation)


def vector_error(measured, expected):
    """Use the chord of the unit sphere for a stable angle near zero."""
    chord = math.dist(measured, expected)
    return math.degrees(2 * math.asin(min(1.0, chord / 2)))


def measurement(poses, mounts, measured, rod_axes=None):
    """Use rotations, not the span positions used by the virtual sensor."""
    def link(name):
        return poses.get(f"{MODEL}::{name}") or poses[name]

    model = poses[MODEL]
    position = point(model)
    last_index = max(int(name.rsplit("_", 1)[1]) for name in poses
                     if name.rsplit("::", 1)[-1].startswith("segment_")
                     and name.rsplit("_", 1)[1].isdigit()
                     and ("::" not in name or name.startswith(f"{MODEL}::")))
    positions = {end: point(mount) for end, mount in mounts.items()}
    tip_offset = apply_rotation(model.rotation, point(link("tether_tip")))
    tip = tuple(a + b for a, b in zip(position, tip_offset))
    x_axis = apply_rotation(model.rotation, (1, 0, 0))
    y_axis = apply_rotation(model.rotation, (0, 1, 0))
    z_axis = apply_rotation(model.rotation, (0, 0, 1))
    rpy = tuple(map(math.degrees, (
        math.atan2(y_axis[2], z_axis[2]), math.atan2(-x_axis[2], math.hypot(*x_axis[:2])),
        math.atan2(x_axis[1], x_axis[0]),
    )))
    row = [*position, *rpy, math.dist(positions["drone"], positions["anchor"]),
           math.dist(tip, positions["anchor"])]
    terminals = (("drone", "segment_1", 1), ("anchor", f"segment_{last_index}", -1))
    directions = []
    for end, name, sign in terminals:
        rod_axis = rod_axes[name] if rod_axes is not None else (1, 0, 0)
        axis = apply_rotation(link(name).rotation, tuple(sign * v for v in rod_axis))
        world_axis = apply_rotation(model.rotation, axis)
        reference = apply_rotation(mounts[end].rotation, world_axis, inverse=True)
        azimuth, elevation = measured[end]
        az = math.radians(azimuth if math.isfinite(azimuth) else 0)
        el = math.radians(elevation)
        measured_axis = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el))
        directions.extend(apply_rotation(mounts[end].rotation, measured_axis))
        ref_az, ref_el = angles(reference)
        row.extend((azimuth, elevation, ref_az, ref_el, difference(azimuth, ref_az),
                    elevation - ref_el, vector_error(measured_axis, reference), *positions[end]))
    # The last terminal wrench is expressed in its child link (tether_tip), not the last rod.
    row.extend(apply_rotation(link("tether_tip").rotation, axis, inverse=True))
    # Rod centers lie between successive endpoints. Subtract enough for the
    # radius of the rods and the maximum extent of the red terminal sphere.
    vertices = [link(f"segment_{i}") for i in range(1, last_index + 1)] + [link("tether_tip")]
    min_z = position[2] + min(apply_rotation(model.rotation, point(p))[2] for p in vertices)
    row.extend((min_z - 0.0135, *directions))
    return row


def summarize(rows, hover_start):
    """Separate the full capture, flight samples and optional hover window."""
    home = statistics.median(row["z_m"] for row in rows if row["sim_s"] <= 1.0)
    airborne = [row for row in rows if row["z_m"] >= home + MIN_FLIGHT_HEIGHT_M]
    hover = ([row for row in rows if hover_start <= row["sim_s"] <= hover_start + HOVER_DURATION_S]
             if hover_start is not None else [])
    groups = {"capture": rows, "airborne": airborne, "requested_hover_window": hover}
    result = {"samples": len(rows), "duration_s": rows[-1]["sim_s"], "initial_z_m": home,
              "peak_height_gain_m": max(row["z_m"] - home for row in rows),
              "max_sample_gap_s": max(b["sim_s"] - a["sim_s"]
                                      for a, b in zip(rows, rows[1:]))}
    for group, data in groups.items():
        stats = result[group] = {"samples": len(data)}
        if not data:
            continue
        stats.update({
            "z_min_m": min(r["z_m"] for r in data),
            "z_max_m": max(r["z_m"] for r in data),
            "xy_excursion_m": max(math.hypot(r["x_m"] - data[0]["x_m"],
                                            r["y_m"] - data[0]["y_m"]) for r in data),
            "roll_max_abs_deg": max(abs(r["roll_deg"]) for r in data),
            "pitch_max_abs_deg": max(abs(r["pitch_deg"]) for r in data),
            "anchor_gap_max_m": max(r["anchor_gap_m"] for r in data),
            "anchor_mount_drift_max_m": max(math.dist(
                [r[f"anchor_mount_{axis}_m"] for axis in "xyz"],
                [data[0][f"anchor_mount_{axis}_m"] for axis in "xyz"],
            ) for r in data),
            "endpoint_distance_max_m": max(r["endpoint_distance_m"] for r in data),
        })
        if group == "requested_hover_window":
            stats["stable_at_20cm_or_higher"] = (
                data[-1]["sim_s"] - data[0]["sim_s"] >= HOVER_DURATION_S - 0.10
                and stats["z_min_m"] >= home + MIN_FLIGHT_HEIGHT_M
                and stats["z_max_m"] - stats["z_min_m"] <= HOVER_MAX_EXCURSION_M
                and stats["xy_excursion_m"] <= HOVER_MAX_EXCURSION_M
                and max(stats["roll_max_abs_deg"], stats["pitch_max_abs_deg"])
                <= HOVER_MAX_TILT_DEG
            )
        for end in FRAMES:
            errors = [r[f"{end}_vector_error_deg"] for r in data]
            stats[end] = {
                "vector_rms_deg": math.sqrt(statistics.mean(e * e for e in errors)),
                "vector_max_deg": max(errors),
                "elevation_mean_deg": statistics.mean(r[f"{end}_el_deg"] for r in data),
                "azimuth_undefined_samples": sum(
                    not math.isfinite(r[f"{end}_az_deg"]) for r in data
                ),
            }
    return result


def read_capture(path):
    """Load data from a recorded CSV for offline analysis."""
    with path.open(newline="") as handle:
        return [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(handle)]


def circular_mean(values):
    """Average wrapped angles without averaging opposite sides of the branch cut."""
    radians = [math.radians(value) for value in values if math.isfinite(value)]
    if not radians:
        return None
    x = sum(map(math.cos, radians))
    y = sum(map(math.sin, radians))
    return math.degrees(math.atan2(y, x)) if math.hypot(x, y) > 1e-9 else None


def orbit_metrics(data, phase):
    """Measure actual orbit winding, radius and height in the Gazebo world."""
    cx, cy, _ = phase["anchor_world_m"]
    radius = phase["radius_reference_m"]
    z_ref = phase["altitude_reference_m"]
    radials = [(row["x_m"] - cx, row["y_m"] - cy) for row in data]
    angles_deg = [math.degrees(math.atan2(y, x)) for x, y in radials]
    turns = sum(difference(b, a) for a, b in zip(angles_deg, angles_deg[1:])) / 360
    radii = [math.hypot(x, y) for x, y in radials]
    heights = [row["z_m"] for row in data]
    return {
        "signed_turns": turns,
        "completed_orbit": (phase["reference_completed"]
                            and abs(turns - phase["direction"]) <= 0.01
                            and min(radii) > radius / 2),
        "radius_mean_m": statistics.mean(radii),
        "radius_error_rms_m": math.sqrt(statistics.mean((r - radius)**2 for r in radii)),
        "altitude_mean_m": statistics.mean(heights),
        "altitude_min_m": min(heights),
        "altitude_max_m": max(heights),
        "altitude_error_rms_m": math.sqrt(statistics.mean((h - z_ref)**2 for h in heights)),
    }


def summarize_phases(rows, flight):
    """Align MAVLink mission dwell windows with the Gazebo sensor capture."""
    result = []
    yaw_origin = None
    for phase in flight["phases"]:
        data = [row for row in rows if phase["start_ns"] <= row["sim_time_ns"] <= phase["end_ns"]]
        summary = dict(phase, samples=len(data))
        result.append(summary)
        if not data:
            continue
        summary["full_window_captured"] = (
            data[0]["sim_time_ns"] - phase["start_ns"] <= 100_000_000
            and phase["end_ns"] - data[-1]["sim_time_ns"] <= 100_000_000
        )
        xyz = [statistics.mean(row[f"{axis}_m"] for row in data) for axis in "xyz"]
        yaw = circular_mean(row["yaw_deg"] for row in data)
        if yaw_origin is None:
            yaw_origin = yaw
        summary.update({
            "position_mean_m": xyz,
            "yaw_mean_deg": yaw,
            "yaw_change_max_abs_deg": max(abs(difference(row["yaw_deg"], yaw_origin))
                                          for row in data) if yaw_origin is not None else None,
            "endpoint_distance_max_m": max(row["endpoint_distance_m"] for row in data),
        })
        if "radius_reference_m" in phase:
            summary.update(orbit_metrics(data, phase))
        else:
            summary["position_error_m"] = math.dist(xyz, phase["target_world_m"])
        for end in FRAMES:
            values = summary[end] = {}
            for key in ("az_deg", "el_deg", "ref_az_deg", "ref_el_deg"):
                readings = [row[f"{end}_{key}"] for row in data]
                values[key] = (circular_mean(readings) if "az" in key
                               else statistics.mean(readings))
            for key in ("az_error_deg", "el_error_deg", "vector_error_deg"):
                errors = [row[f"{end}_{key}"] for row in data
                          if math.isfinite(row[f"{end}_{key}"])]
                values[f"{key}_rms"] = (
                    math.sqrt(statistics.mean(e * e for e in errors)) if errors else None
                )
    return result


def join_wrenches(directory, rows):
    """Project child-to-parent forces along the cable using simulated timestamps."""
    if "tip_axis_x" not in rows[0]:
        return {}
    stamps = [row["sim_time_ns"] for row in rows]
    axes_path = directory / "segment_axes.json"
    root_axis = json.loads(axes_path.read_text())["segment_1"] if axes_path.is_file() else (1, 0, 0)
    result = {}
    for end in WRENCH_TOPICS:
        path = directory / f"{end}_wrench.csv"
        if not path.is_file():
            continue
        samples = read_capture(path)
        projected = []
        for sample in samples:
            stamp = sample["sim_time_ns"]
            i = bisect_left(stamps, stamp)
            candidates = range(max(0, i - 1), min(i + 1, len(stamps)))
            j = min(candidates, key=lambda k: abs(stamps[k] - stamp))
            dt = abs(stamps[j] - stamp)
            if dt > WRENCH_ALIGNMENT_NS:
                continue
            if end == "drone":
                axial = sum(sample[f"f{a}_n"] * v for a, v in zip("xyz", root_axis))
            else:
                # Reverse child-on-parent to get the cable force on the tip.
                axial = -sum(sample[f"f{axis}_n"] * rows[j][f"tip_axis_{axis}"] for axis in "xyz")
            projected.append({**sample, "sim_s": (stamp - stamps[0]) * 1e-9,
                              "axial_n": axial, "pose_delta_s": dt * 1e-9})
        fields = (*WRENCH_FIELDS, "sim_s", "axial_n", "pose_delta_s")
        with (directory / f"{end}_tension.csv").open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fields)
            writer.writeheader()
            writer.writerows(projected)
        result[end] = {"received_samples": len(samples), "matched_samples": len(projected),
                       "samples": projected}
    return result


def tension_stats(rows, start=None, end=None):
    """Summarize signed axial force and resultant magnitude over a phase."""
    selected = [r for r in rows if start is None or start <= r["sim_time_ns"] <= end]
    if not selected:
        return {"samples": 0}
    return {"samples": len(selected),
            "axial_mean_n": statistics.mean(r["axial_n"] for r in selected),
            "axial_max_n": max(r["axial_n"] for r in selected),
            "force_norm_max_n": max(r["force_norm_n"] for r in selected)}


def write_summary(directory, rows, hover_start):
    """Save and print the summary for a recorded flight."""
    summary = summarize(rows, hover_start)
    wrenches = join_wrenches(directory, rows)
    if wrenches:
        summary["wrenches"] = {
            end: {**info, "samples": tension_stats(info["samples"])}
            for end, info in wrenches.items()
        }
    phases_path = directory / "phases.json"
    if phases_path.is_file():
        flight = json.loads(phases_path.read_text())
        phases = summarize_phases(rows, flight)
        for phase in phases:
            phase["tension"] = {
                end: tension_stats(info["samples"], phase["start_ns"], phase["end_ns"])
                for end, info in wrenches.items()
            }
        is_orbit = any("radius_reference_m" in phase for phase in phases)
        key = "orbit_flight" if is_orbit else "lateral_flight"
        summary[key] = mission = {**flight, "phases": phases}
        if phases and phases[0].get("yaw_mean_deg") is not None:
            first, last = phases[0], phases[-1]
            active = [row for row in rows if first["start_ns"] <= row["sim_time_ns"]
                      <= last["end_ns"]]
            mission["yaw_change_max_abs_deg"] = max(
                abs(difference(row["yaw_deg"], first["yaw_mean_deg"])) for row in active
            )
            mission["endpoint_distance_max_m"] = max(row["endpoint_distance_m"] for row in active)
    report = json.dumps(summary, indent=2, allow_nan=False) + "\n"
    (directory / "summary.json").write_text(report)
    print(report, end="")


PROJECT_ROOT = Path(__file__).resolve().parents[3]


def running_scenario_domains():
    """Return {scenario_dir: ROS_DOMAIN_ID} for the PX4 SITL processes now running."""
    found = {}
    for cmdline in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args = cmdline.read_bytes().split(b"\0")
        except OSError:
            continue
        if not args or not args[0].endswith(b"/px4") or b"-w" not in args:
            continue
        index = args.index(b"-w") + 1
        if index >= len(args):
            continue
        scenario = Path(args[index].decode(errors="replace"))
        marker = scenario / "ros_domain_id"
        if marker.is_file():
            found[scenario] = marker.read_text().strip()
    return found


def require_matching_ros_domain():
    """Fail fast when this terminal cannot see the running simulation over ROS."""
    own = os.environ.get("ROS_DOMAIN_ID", "0") or "0"
    domains = running_scenario_domains()
    if domains and own not in domains.values():
        listed = ", ".join(f"{path.name}: {value}" for path, value in domains.items())
        raise SystemExit(
            f"ROS_DOMAIN_ID mismatch: this terminal uses {own}, the running simulation "
            f"uses {listed}. Run 'export ROS_DOMAIN_ID=<same value>' here, or restart the "
            "launch with the same value in every terminal.")


def adopt_calibration(runtime, output, poses):
    """Copy segment_axes.json from the running scenario if it matches the live cable."""
    if runtime == "latest":
        candidates = sorted((PROJECT_ROOT / "build").glob("px4-post-*/segment_axes.json"),
                            key=lambda path: path.stat().st_mtime)
        source = candidates[-1] if candidates else None
    else:
        source = Path(runtime) / "segment_axes.json"
    if source is None or not source.is_file():
        return None
    axes = json.loads(source.read_text())
    live = {name.rsplit("::", 1)[-1] for name in poses}
    live = {name for name in live if name.startswith("segment_") and name[8:].isdigit()}
    if not live or set(axes) != live:
        # A stale scenario with another link count must not calibrate this flight.
        return None
    shutil.copy2(source, output / "segment_axes.json")
    print(f"Neutral-frame calibration: {source}", flush=True)
    return axes


def main():
    """Run the synchronized recorder or recompute a previous summary."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--duration", type=float, default=60.0,
                        help="Simulated seconds to record.")
    parser.add_argument("--hover-start", type=float,
                        help="Start of a five-second window to assess.")
    parser.add_argument("--geometry-csv", type=Path,
                        help="Also record world link origins at up to 10 Hz.")
    parser.add_argument("--summarize-only", action="store_true",
                        help="Recompute summary.json from an existing measurements.csv.")
    parser.add_argument("--runtime", metavar="DIR|latest",
                        help="Copy segment_axes.json from this scenario (or the newest "
                             "build/px4-post-*) once its link names match the live cable.")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 2:
        parser.error("--duration must be at least 2 simulated seconds")
    if not args.summarize_only and args.hover_start is not None and not (
        0 <= args.hover_start <= args.duration - HOVER_DURATION_S
    ):
        parser.error("--hover-start must leave five seconds before the end")
    if args.summarize_only:
        rows = read_capture(args.output / "measurements.csv")
        if len(rows) < 2:
            parser.error("at least two samples are required")
        if args.hover_start is not None and not (
            0 <= args.hover_start <= rows[-1]["sim_s"] - HOVER_DURATION_S
        ):
            parser.error("--hover-start must leave five recorded seconds before the end")
        write_summary(args.output, rows, args.hover_start)
        return
    require_matching_ros_domain()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("check_x500_tether_angles")
    pending = OrderedDict()
    rows = []
    wrenches = {end: {} for end in WRENCH_TOPICS}
    first = latest = None
    last_wall = time.monotonic()
    rod_axes = None

    def receive(stamp, key, value):
        nonlocal first, latest, last_wall, rod_axes
        if latest is not None and stamp <= latest:
            return
        sample = pending.setdefault(stamp, {})
        sample[key] = value
        while len(pending) > 150:
            pending.popitem(last=False)
        if len(sample) < 4:
            return
        pending.pop(stamp, None)
        try:
            calibration = args.output / "segment_axes.json"
            if rod_axes is None and calibration.is_file():
                rod_axes = json.loads(calibration.read_text())
            if rod_axes is None and args.runtime:
                rod_axes = adopt_calibration(args.runtime, args.output, sample["poses"])
                if rod_axes is None:
                    return  # Never record samples with uncalibrated neutral frames.
            values = measurement(sample["poses"], sample["mounts"],
                                 {end: sample[end] for end in FRAMES}, rod_axes)
        except (KeyError, ValueError):
            # Gazebo can publish a pose batch before all links are present.
            return
        if not all(
            math.isfinite(value)
            or (math.isnan(value) and key.endswith(("az_deg", "az_error_deg")))
            for key, value in zip(FIELDS[2:], values)
        ):
            return
        if first is None:
            first = stamp
        latest = stamp
        last_wall = time.monotonic()
        row = dict(zip(FIELDS, ((stamp - first) * 1e-9, stamp, *values)))
        rows.append(row)
        writer.writerow(row)
        geometry.record(stamp, row["sim_s"], sample["poses"], MODEL)

    def poses_callback(msg):
        if msg.transforms:
            names = {}
            duplicate = set()
            for item in msg.transforms:
                if item.child_frame_id in names:
                    duplicate.add(item.child_frame_id)
                names[item.child_frame_id] = item.transform
            for name in duplicate:
                names.pop(name, None)
            receive(stamp_ns(msg.transforms[0].header), "poses", names)

    def tf_callback(msg):
        by_frame = {item.child_frame_id: item for item in msg.transforms
                    if item.header.frame_id == "world"}
        if not set(FRAMES.values()) <= by_frame.keys():
            return
        stamps = {stamp_ns(by_frame[frame].header) for frame in FRAMES.values()}
        if len(stamps) == 1:
            receive(stamps.pop(), "mounts",
                    {end: by_frame[frame].transform for end, frame in FRAMES.items()})

    node.create_subscription(TFMessage, POSE_TOPIC, poses_callback, qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf", tf_callback, qos_profile_sensor_data)
    for end, topic in WRENCH_TOPICS.items():
        def wrench_callback(msg, end=end):
            stamp = stamp_ns(msg.header)
            force = vector_xyz(msg.wrench.force)
            if stamp > 0 and all(map(math.isfinite, force)):
                values = (stamp, *force, math.hypot(*force))
                wrenches[end][stamp] = dict(zip(WRENCH_FIELDS, values))

        node.create_subscription(WrenchStamped, topic, wrench_callback, qos_profile_sensor_data)
    for end, frame in FRAMES.items():
        def angle_callback(msg, end=end, frame=frame):
            if msg.header.frame_id == frame:
                receive(stamp_ns(msg.header), end, (msg.vector.x, msg.vector.y))

        node.create_subscription(Vector3Stamped, f"/tether/{end}/angles_sensor_deg",
                                 angle_callback, qos_profile_sensor_data)
    completed = True
    try:
        with (args.output / "measurements.csv").open("w", newline="", buffering=1) as handle, \
                GeometryRecorder(args.geometry_csv) as geometry:
            writer = csv.DictWriter(handle, FIELDS)
            writer.writeheader()
            next_domain_check = time.monotonic()
            while not rows or rows[-1]["sim_s"] < args.duration:
                if not rows and time.monotonic() >= next_domain_check:
                    # The launch may start after the recorder; re-check until data arrives.
                    require_matching_ros_domain()
                    next_domain_check = time.monotonic() + 2.0
                if time.monotonic() - last_wall > (10 if rows else 45):
                    print("Synchronized X500 data stopped; keeping the partial capture.")
                    completed = False
                    break
                rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        completed = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        for end, packets in wrenches.items():
            with (args.output / f"{end}_wrench.csv").open("w", newline="") as handle:
                writer = csv.DictWriter(handle, WRENCH_FIELDS)
                writer.writeheader()
                writer.writerows(packets[stamp] for stamp in sorted(packets))
    if len(rows) >= 2:
        write_summary(args.output, rows, args.hover_start)
        if not completed:
            raise SystemExit(1)
    else:
        raise SystemExit("No usable measurement window recorded.")


if __name__ == "__main__":
    main()
