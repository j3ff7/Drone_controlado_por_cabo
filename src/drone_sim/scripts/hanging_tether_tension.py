"""Build and measure the hanging tether with or without a proof mass."""

import argparse
from bisect import bisect_left
from contextlib import contextmanager
import csv
import json
import math
import os
from pathlib import Path
import selectors
import statistics
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
WORLD = "hanging_tether"
G = 9.80665
HEIGHT = 3.0
LINK_COUNT = 32
LINK_LENGTH = 0.08
UPPER = "/tether/hanging/upper/wrench"
INBOARD = "/tether/hanging/inboard/wrench"
LOWER = "/tether/hanging/lower/wrench"
PROOF_RADIUS = 0.035
HORIZONTAL_SLACK = 0.005
POSES = f"/world/{WORLD}/pose/info"
STATS = f"/world/{WORLD}/stats"
ANGLE_SENSOR_NAME = "hanging_upper"
ANGLE_TOPIC = f"/tether/{ANGLE_SENSOR_NAME}/angles_sensor_deg"


def upper_angle_config():
    return {
        "pose_topic": POSES,
        "world_frame": "world",
        "axis_length_m": 0.15,
        "arrow_length_m": 0.24,
        "sensors": [
            {
                "name": ANGLE_SENSOR_NAME,
                "frame_id": "hanging_upper_tether_sensor",
                "mount": {"model": "tether", "link": "tether_root"},
                "mount_xyz_m": [0.0, 0.0, 0.0],
                "mount_rpy_deg": [0.0, 0.0, 0.0],
                "direction_from": {"model": "tether", "link": "segment_1"},
                "direction_to": {"model": "tether", "link": "segment_2"},
            }
        ],
    }


@contextmanager
def angle_recorder(config):
    if config is None:
        yield None, {}
        return
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Vector3Stamped
    from rclpy.qos import qos_profile_sensor_data
    from drone_sim.garden_pose_bridge import convert_poses
    from drone_sim.tether_angle_sensor import AngleSensorNode

    samples = {}

    def receive(msg):
        stamp = msg.header.stamp
        if msg.header.frame_id == config["sensors"][0]["frame_id"]:
            samples[stamp.sec * 10**9 + stamp.nanosec] = (msg.vector.x, msg.vector.y)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = AngleSensorNode(config, draw_markers=False)
        node.create_subscription(Vector3Stamped, ANGLE_TOPIC, receive, qos_profile_sensor_data)

        def feed(pose_batch):
            node.on_poses(convert_poses(pose_batch))
            rclpy.spin_once(node, timeout_sec=0)

        yield feed, samples
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.005)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def add(parent, tag, text=None, **attributes):
    element = ET.SubElement(parent, tag, **attributes)
    element.text = text
    return element


def add_world_control(gui):
    control = add(gui, "plugin", filename="WorldControl", name="World control")
    panel = add(control, "gz-gui")
    add(panel, "title", "World control")
    for key, kind, value in (
        ("showTitleBar", "bool", "false"),
        ("resizable", "bool", "false"),
        ("height", "double", "72"),
        ("z", "double", "1"),
        ("state", "string", "floating"),
    ):
        add(panel, "property", value, type=kind, key=key)
    anchors = add(panel, "anchors", target="3D View")
    for edge in ("left", "top"):
        add(anchors, "line", own=edge, target=edge)
    for option in ("play_pause", "step", "start_paused", "use_event"):
        add(control, option, "true")


def build(
    output, sensors, tilt_deg, proof_mass_kg=0.0, pivot_damping=None, internal_damping=None
):
    params = json.loads(
        (PACKAGE / "tether_package/parameters/tether_parameters_catenary.json").read_text()
    )
    tilt = math.radians(tilt_deg)
    params.update(
        num_links=LINK_COUNT,
        length=LINK_LENGTH,
        fix_tip=False,
        tip_target_x=math.sin(tilt),
        tip_target_y=0.0,
        tip_target_z=-math.cos(tilt),
    )
    if tilt_deg == 90:
        params.update(
            fix_tip=True,
            arch_upward=False,
            attachment_x=LINK_COUNT * LINK_LENGTH - HORIZONTAL_SLACK,
            attachment_y=0.0,
            attachment_z=0.0,
        )
    if internal_damping is not None:
        params["joint_damping"] = internal_damping
    configuration = output / "parameters.json"
    configuration.write_text(json.dumps(params, indent=2) + "\n")
    generated = output / "generated"
    subprocess.run(
        [
            sys.executable,
            str(PACKAGE / "models/build_tether.py"),
            "--parameters",
            str(configuration),
            "--output-dir",
            str(generated),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    cable = ET.parse(generated / "model.sdf").find("model")
    tip_link = cable.find("link[@name='tether_tip']")
    tip_joint = cable.find("joint[@name='tip_joint']")
    if proof_mass_kg:
        # Replace the default adapter instead of counting its mass on top of the load.
        tip_link.set("name", "proof_mass")
        visual = tip_link.find("visual")
        visual.remove(visual.find("pose"))
        for geometry in ("visual", "collision"):
            tip_link.find(f"{geometry}/geometry/sphere/radius").text = str(PROOF_RADIUS)
        tip_link.find("inertial/mass").text = str(proof_mass_kg)
        for axis in "xyz":
            tip_link.find(f"inertial/inertia/i{axis}{axis}").text = str(
                0.4 * proof_mass_kg * PROOF_RADIUS**2
            )
        tip_joint.set("type", "ball")
        tip_joint.find("child").text = "proof_mass"
        for tag in ("axis", "axis2", "sensor"):
            tip_joint.remove(tip_joint.find(tag))
    else:
        cable.remove(tip_link)
        cable.remove(tip_joint)
    cable.remove(cable.find("plugin"))
    cable.set("canonical_link", "tether_root")
    add(cable, "pose", f"0 0 {HEIGHT} 0 0 0")
    for segment in cable.findall("link"):
        if segment.get("name").startswith("segment_"):
            # The calibration view needs contrast; collision geometry is untouched.
            segment.find("visual/geometry/cylinder/radius").text = "0.008"
            segment.find("visual/material/ambient").text = "0.9 0.35 0.05 1"
            segment.find("visual/material/diffuse").text = "0.95 0.44 0.08 1"
    upper = cable.find("joint[@name='joint_1']")
    upper.remove(upper.find("sensor"))
    if pivot_damping is not None:
        upper.set("type", "revolute")
        axis = add(upper, "axis")
        add(axis, "xyz", "0 1 0", expressed_in="tether_root")
        add(add(axis, "dynamics"), "damping", str(pivot_damping))
    mount = add(cable, "joint", name="mast_attachment", type="fixed")
    add(mount, "parent", "world")
    add(mount, "child", "tether_root")

    tree = ET.parse(PACKAGE / "worlds/rover_orbit.sdf")
    world = tree.find("world")
    world.set("name", WORLD)
    world.remove(world.find("include"))
    world.remove(world.find("model[@name='orbit_anchor']"))
    gui = world.find("gui")
    gui.find("plugin[@filename='MinimalScene']/camera_pose").text = "4 -4 2.6 0 0.17 2.25"
    add_world_control(gui)
    add(world, "gravity", f"0 0 {-G}")
    mast = add(world, "model", name="mast")
    add(mast, "static", "true")
    frame = add(mast, "link", name="fixture")
    for name, pose, size in (
        ("upright", "-0.85 0 1.5 0 0 0", "0.08 0.08 3"),
        ("arm", "-0.425 0 3.04 0 0 0", "0.93 0.08 0.08"),
    ):
        visual = add(frame, "visual", name=name)
        add(visual, "pose", pose)
        add(add(add(visual, "geometry"), "box"), "size", size)
        add(add(visual, "material"), "diffuse", "0.18 0.40 0.62 1")
    if sensors:
        add(
            world,
            "plugin",
            filename="gz-sim-forcetorque-system",
            name="gz::sim::systems::ForceTorque",
        )
        transducers = [
            (upper, UPPER, "parent"),
            (cable.find(f"joint[@name='joint_{LINK_COUNT}']"), INBOARD, "child"),
        ]
        if proof_mass_kg:
            transducers.append((tip_joint, LOWER, "parent"))
        for joint, topic, force_frame in transducers:
            sensor = add(joint, "sensor", name=topic.split("/")[-2], type="force_torque")
            add(sensor, "always_on", "true")
            add(sensor, "update_rate", "250" if tilt_deg == 90 else "50")
            add(sensor, "topic", topic)
            settings = add(sensor, "force_torque")
            add(settings, "frame", force_frame)
            add(settings, "measure_direction", "child_to_parent")
    world.append(cable)
    ET.register_namespace("gz", "http://gazebosim.org/schema")
    ET.indent(tree)
    tree.write(output / "world.sdf", encoding="utf-8", xml_declaration=True)
    masses = [
        float(cable.find(f"link[@name='segment_{i}']/inertial/mass").text)
        for i in range(1, LINK_COUNT + 1)
    ]
    cable_mass = math.fsum(masses)
    expected_lower = (
        {"expected_lower_n": proof_mass_kg * G}
        if proof_mass_kg
        else {"expected_free_end_n": 0.0}
    )
    return {
        "mass_kg": cable_mass,
        "last_link_mass_kg": masses[-1],
        "length_m": LINK_COUNT * LINK_LENGTH,
        "segments": LINK_COUNT,
        "gravity_mps2": G,
        "proof_mass_kg": proof_mass_kg,
        "pivot_damping_nm_s_per_rad": pivot_damping,
        "internal_damping_nm_s_per_rad": params["joint_damping"],
        "wrench_rate_hz": 250 if tilt_deg == 90 else 50,
        "initial_slack_m": HORIZONTAL_SLACK if tilt_deg == 90 else 0.0,
        "expected_upper_n": (cable_mass + proof_mass_kg) * G,
        "expected_inboard_n": (masses[-1] + proof_mass_kg) * G,
        **expected_lower,
    }


def seconds(value):
    return int(value.get("sec", 0)) + int(value.get("nsec", 0)) * 1e-9


def xyz(value):
    return tuple(float(value.get(axis, 0.0)) for axis in "xyz")


def link_axis(pose):
    q = pose["orientation"]
    x, y, z, w = (q.get(axis, 0.0) for axis in "xyzw")
    return (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y))


def elevation_deg(x, y, z):
    return math.degrees(math.atan2(-z, math.hypot(x, y)))


def pose_row(message):
    stamp = seconds(message["header"]["stamp"])
    links = {pose["name"].rsplit("::", 1)[-1]: pose for pose in message.get("pose", [])}
    if not {"tether_root", "segment_1", "segment_2", f"segment_{LINK_COUNT}"} <= links.keys():
        return None
    root, start, second, last = [
        xyz(links[key].get("position", {}))
        for key in ("tether_root", "segment_1", "segment_2", f"segment_{LINK_COUNT}")
    ]
    axis = link_axis(links[f"segment_{LINK_COUNT}"])
    # Links are relative to the tether model, which has a fixed identity rotation.
    tip = tuple(p + LINK_LENGTH * d for p, d in zip(last, axis))
    tangent = tuple(b - a for a, b in zip(start, second))
    length = math.hypot(*tangent)
    mass_center = xyz(links["proof_mass"].get("position", {})) if "proof_mass" in links else tip
    angle = math.degrees(math.atan2(mass_center[0] - root[0], root[2] - mass_center[2]))
    first_axis = link_axis(links["segment_1"])
    second_axis = link_axis(links["segment_2"])
    local_elevation = elevation_deg(*first_axis)
    chord_elevation = elevation_deg(*(p - r for p, r in zip(mass_center, root)))
    first_pitch = math.degrees(math.atan2(-first_axis[2], first_axis[0]))
    second_pitch = math.degrees(math.atan2(-second_axis[2], second_axis[0]))
    return (
        stamp,
        *root,
        *tip,
        *(v / length for v in tangent),
        *mass_center,
        angle,
        local_elevation,
        chord_elevation,
        *start,
        *second,
        first_pitch,
        second_pitch,
    )


def capture(
    output, sensors, duration, proof_mass_kg, angle_feed=None, on_stats=None, gui=False
):
    env = dict(os.environ, GZ_PARTITION=f"hanging_{uuid.uuid4().hex}")
    topics = {POSES: [], STATS: [], **({UPPER: [], INBOARD: []} if sensors else {})}
    if sensors and proof_mass_kg:
        topics[LOWER] = []
    listeners = []
    with (output / "gazebo.log").open("w") as log, selectors.DefaultSelector() as selector:
        server = viewer = None
        try:
            for topic in topics:
                listener = subprocess.Popen(
                    [
                        "gz",
                        "topic",
                        "--force-version",
                        "12",
                        "-e",
                        "--json-output",
                        "-t",
                        topic,
                    ],
                    stdout=subprocess.PIPE,
                    env=env,
                )
                listeners.append(listener)
                selector.register(listener.stdout, selectors.EVENT_READ, (topic, bytearray()))
            time.sleep(0.4)
            server = subprocess.Popen(
                ["gz", "sim", "--force-version", "7", "-s", "-r", str(output / "world.sdf")],
                stdout=log,
                stderr=subprocess.STDOUT,
                env=env,
            )
            if gui:
                viewer = subprocess.Popen(
                    ["gz", "sim", "--force-version", "7", "-g", str(output / "world.sdf")],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    env=env,
                )
            deadline = time.monotonic() + max(120, 3 * duration)
            sim_end = 0.0
            while sim_end < duration:
                if server.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f"Gazebo did not reach {duration:g} s; see {log.name}")
                for key, _ in selector.select(0.5):
                    topic, buffer = key.data
                    chunk = os.read(key.fd, 65536)
                    if not chunk:
                        raise RuntimeError(f"Gazebo topic reader stopped: {topic}")
                    buffer.extend(chunk)
                    while (end := buffer.find(b"\n")) >= 0:
                        message = json.loads(buffer[:end])
                        del buffer[: end + 1]
                        topics[topic].append(message)
                        if topic == POSES and angle_feed is not None:
                            angle_feed(message)
                        if topic == STATS:
                            sim_end = seconds(message["simTime"])
                            if on_stats is not None:
                                on_stats(sim_end, env)
        finally:
            for process in [*listeners, viewer, server]:
                if process is None:
                    continue
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
    return topics


def write_csv(path, fields, rows):
    with path.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(fields)
        writer.writerows(rows)


def compare_tip(poses, baseline):
    with (baseline / "poses.csv").open() as handle:
        rows = list(csv.DictReader(handle))
    times = [float(row["sim_s"]) for row in rows]
    points = [tuple(float(row[f"tip_{axis}_m"]) for axis in "xyz") for row in rows]
    distances = []
    for row in poses:
        t = row[0]
        right = bisect_left(times, t)
        if right == 0 or right == len(rows):
            continue
        before, after = times[right - 1], times[right]
        ratio = (t - before) / (after - before)
        reference = tuple(a + ratio * (b - a) for a, b in zip(points[right - 1], points[right]))
        distances.append(math.dist(row[4:7], reference))
    if not distances:
        raise RuntimeError("No overlapping simulated timestamps in the baseline.")
    return {
        "samples": len(distances),
        "tip_difference_rms_m": math.sqrt(statistics.mean(d * d for d in distances)),
        "tip_difference_max_m": max(distances),
    }


def report_angles(output, poses, angle_samples, duration):
    pose_index = {round(row[0] * 1e9): row for row in poses}
    rows = []
    for stamp, (azimuth, measured) in sorted(angle_samples.items()):
        pose = pose_index.get(stamp)
        if pose is None or pose[0] > duration:
            continue
        link, chord = pose[14:16]
        rows.append(
            (pose[0], azimuth, measured, link, chord, measured - link, measured - chord)
        )
    if len(rows) < 2 or not all(math.isfinite(row[2]) for row in rows):
        raise RuntimeError("Missing or non-finite upper elevation measurements.")
    write_csv(
        output / "upper_angles.csv",
        (
            "sim_s",
            "azimuth_deg",
            "elevation_deg",
            "first_link_elevation_deg",
            "chord_elevation_deg",
            "link_error_deg",
            "delta_vs_chord_deg",
        ),
        rows,
    )
    first, last = rows[0], rows[-1]
    max_gap = max(b[0] - a[0] for a, b in zip(rows, rows[1:]))
    max_error = max(abs(row[5]) for row in rows)
    return {
        "topic": ANGLE_TOPIC,
        "samples": len(rows),
        "first_sample_s": first[0],
        "last_sample_s": last[0],
        "max_gap_s": max_gap,
        "initial_local_deg": first[2],
        "initial_chord_deg": first[4],
        "min_elevation_deg": min(row[2] for row in rows),
        "max_elevation_deg": max(row[2] for row in rows),
        "link_error_max_deg": max_error,
        "max_local_chord_difference_deg": max(abs(row[6]) for row in rows),
    }


def report(
    output, physical, messages, duration, baseline, angle_samples=None, static_check=True
):
    poses = [row for msg in messages[POSES] if (row := pose_row(msg)) is not None]
    if (
        not poses
        or poses[-1][0] < duration - 1
        or not all(math.isfinite(value) for row in poses for value in row)
    ):
        raise RuntimeError("Incomplete cable pose stream.")
    write_csv(
        output / "poses.csv",
        (
            "sim_s",
            "root_x_m",
            "root_y_m",
            "root_z_m",
            "tip_x_m",
            "tip_y_m",
            "tip_z_m",
            "t_x",
            "t_y",
            "t_z",
            "mass_x_m",
            "mass_y_m",
            "mass_z_m",
            "swing_deg",
            "first_link_elevation_deg",
            "chord_elevation_deg",
            "first_x_m",
            "first_y_m",
            "first_z_m",
            "second_x_m",
            "second_y_m",
            "second_z_m",
            "first_link_xz_angle_deg",
            "second_link_xz_angle_deg",
        ),
        poses,
    )
    stats = [(seconds(m["simTime"]), seconds(m["realTime"])) for m in messages[STATS]]
    stats = [p for p in stats if 2 <= p[0] <= duration]
    if len(stats) < 2 or stats[-1][1] <= stats[0][1]:
        raise RuntimeError("Incomplete world statistics stream.")
    (s0, w0), (s1, w1) = stats[0], stats[-1]
    result = {
        **physical,
        "sim_s": poses[-1][0],
        "rtf": (s1 - s0) / (w1 - w0),
        "max_tip_horizontal_m": max(math.hypot(*row[4:6]) for row in poses),
        "min_tip_height_m": HEIGHT + min(row[6] for row in poses),
        "max_root_drift_m": max(math.hypot(*row[1:4]) for row in poses),
    }
    result["min_floor_clearance_m"] = (
        HEIGHT
        + min(row[12] for row in poses)
        - (PROOF_RADIUS if physical["proof_mass_kg"] else 0.0)
    )
    result["swing"] = {
        "first_sample_s": poses[0][0],
        "initial_deg": poses[0][13],
        "early_peak_abs_deg": max(abs(row[13]) for row in poses if row[0] <= 2.5),
        "late_peak_abs_deg": max(
            abs(row[13]) for row in poses if duration - 5 <= row[0] <= duration
        ),
        "max_joint_position_error_m": max(math.dist(row[4:7], row[10:13]) for row in poses),
    }
    if baseline:
        previous = json.loads((baseline / "summary.json").read_text())
        if (
            previous["tilt_deg"] != physical["tilt_deg"]
            or previous["duration_s"] != duration
            or previous.get("proof_mass_kg", 0.0) != physical["proof_mass_kg"]
            or previous.get("pivot_damping_nm_s_per_rad")
            != physical["pivot_damping_nm_s_per_rad"]
            or previous.get("internal_damping_nm_s_per_rad", 0.002)
            != physical["internal_damping_nm_s_per_rad"]
            or "upper" in previous
        ):
            raise ValueError(
                "Compare against a sensor-off run with identical load, tilt and duration."
            )
        result["baseline_comparison"] = compare_tip(poses, baseline)
        result["baseline_comparison"]["rtf_without_sensors"] = previous["rtf"]
    measured_ends = []
    times = [row[0] for row in poses]
    for topic, label in ((UPPER, "upper"), (INBOARD, "inboard"), (LOWER, "lower")):
        if topic not in messages:
            continue
        rows = []
        for msg in messages[topic]:
            stamp = seconds(msg["header"]["stamp"])
            force = xyz(msg.get("force", {}))
            torque = xyz(msg.get("torque", {}))
            if label == "upper":
                right = bisect_left(times, stamp)
                left = max(0, right - 1)
                nearest = min(poses[left:right + 1], key=lambda p: abs(p[0] - stamp))
                if abs(nearest[0] - stamp) > 0.02:
                    continue
                tangent = nearest[7:10]
            else:
                tangent = (1.0, 0.0, 0.0)
            axial = sum(f * t for f, t in zip(force, tangent))
            rows.append(
                (
                    stamp,
                    *force,
                    *torque,
                    axial,
                    math.hypot(*(f - axial * t for f, t in zip(force, tangent))),
                )
            )
        write_csv(
            output / f"{label}_wrench.csv",
            (
                "sim_s",
                "fx_n",
                "fy_n",
                "fz_n",
                "mx_nm",
                "my_nm",
                "mz_nm",
                "axial_n",
                "transverse_n",
            ),
            rows,
        )
        steady = [row for row in rows if duration - 5 <= row[0] <= duration]
        if len(steady) < 50 or not all(math.isfinite(value) for row in rows for value in row):
            raise RuntimeError(f"Missing or non-finite wrench data for {label}.")
        result[label] = {
            "samples": len(steady),
            "axial_mean_n": statistics.mean(p[-2] for p in steady),
            "axial_stdev_n": statistics.pstdev(p[-2] for p in steady),
            "transverse_peak_n": max(p[-1] for p in steady),
        }
        peak = max(rows, key=lambda row: row[-2])
        result[label]["axial_peak_n"] = peak[-2]
        result[label]["axial_peak_sim_s"] = peak[0]
        result[label]["axial_min_n"] = min(row[-2] for row in rows)
        measured_ends.append(label)
    checks = {
        "support_drift_under_0_1_mm": result["max_root_drift_m"] < 0.0001,
        "tip_clear_of_floor": result["min_floor_clearance_m"] > 0.0,
    }
    if angle_samples is not None:
        measurement = report_angles(output, poses, angle_samples, duration)
        result["upper_angle"] = measurement
        checks["angle_covers_run"] = (
            measurement["first_sample_s"] < 0.15
            and measurement["last_sample_s"] >= duration - 0.15
            and measurement["max_gap_s"] < 0.15
        )
        checks["angle_agrees_with_first_link_within_0_01_deg"] = (
            measurement["link_error_max_deg"] < 0.01
        )
    if static_check and physical["tilt_deg"] == 0:
        for label in measured_ends:
            expected = physical[f"expected_{label}_n"]
            measured = result[label]
            checks[f"{label}_static_force_within_1_percent"] = (
                abs(measured["axial_mean_n"] - expected) <= 0.01 * expected
                and measured["axial_stdev_n"] <= 0.01 * expected
                and measured["transverse_peak_n"] <= 0.01 * expected
            )
        if "lower" in result:
            load_difference = result["upper"]["axial_mean_n"] - result["lower"]["axial_mean_n"]
            result["measured_cable_weight_n"] = load_difference
            cable_weight = physical["mass_kg"] * G
            checks["upper_minus_lower_matches_cable_weight"] = (
                abs(load_difference - cable_weight) <= 0.01 * cable_weight
            )
    if physical["tilt_deg"] == 90:
        checks["started_near_horizontal"] = 89.0 <= result["swing"]["initial_deg"] <= 91.0
        checks["late_swing_under_15_deg"] = result["swing"]["late_peak_abs_deg"] < 15.0
        checks["proof_mass_stays_attached_within_1_mm"] = (
            result["swing"]["max_joint_position_error_m"] < 0.001
        )
    if baseline:
        checks["tip_difference_under_1_mm"] = (
            result["baseline_comparison"]["tip_difference_max_m"] < 0.001
        )
    return {**result, "checks": checks, "passed": all(checks.values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--without-sensors", action="store_true")
    parser.add_argument("--generate-only", action="store_true")
    parser.add_argument(
        "--compare-against",
        type=Path,
        help="Sensor-off results with the same load, tilt and duration.",
    )
    parser.add_argument("--tilt-deg", default=0.0, type=float, choices=(0.0, 2.0, 90.0))
    parser.add_argument(
        "--duration", type=float, help="Defaults to 12 s, or 35 s for the horizontal drop."
    )
    parser.add_argument(
        "--pivot-damping",
        type=float,
        help="Use a planar top pivot with this damping in N m s/rad.",
    )
    parser.add_argument(
        "--internal-damping",
        type=float,
        help="Override damping of the internal universal joints.",
    )
    parser.add_argument(
        "--proof-mass-kg",
        default=0.0,
        type=float,
        help="End load in kg; zero leaves a free end.",
    )
    parser.add_argument(
        "--upper-angle",
        action="store_true",
        help="Run the reusable ROS 2 angle sensor at the mast.",
    )
    args = parser.parse_args()
    if args.duration is None:
        args.duration = 35.0 if args.tilt_deg == 90 else 12.0
    if not math.isfinite(args.duration) or args.duration < 8:
        parser.error("--duration must be at least 8 simulated seconds")
    if not math.isfinite(args.proof_mass_kg) or args.proof_mass_kg < 0:
        parser.error("--proof-mass-kg must be non-negative and finite")
    if args.pivot_damping is not None and (
        not math.isfinite(args.pivot_damping) or args.pivot_damping < 0
    ):
        parser.error("--pivot-damping must be non-negative and finite")
    if args.internal_damping is not None and (
        not math.isfinite(args.internal_damping) or args.internal_damping < 0
    ):
        parser.error("--internal-damping must be non-negative and finite")
    if args.tilt_deg == 90 and (
        args.pivot_damping is None or args.pivot_damping == 0 or not args.proof_mass_kg
    ):
        parser.error("The horizontal drop requires a proof mass and a positively damped pivot.")
    if args.compare_against and (args.generate_only or args.without_sensors):
        parser.error("--compare-against requires a measured run with sensors")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    sensors = not args.without_sensors
    result = {
        **build(
            output,
            sensors,
            args.tilt_deg,
            args.proof_mass_kg,
            args.pivot_damping,
            args.internal_damping,
        ),
        "tilt_deg": args.tilt_deg,
        "duration_s": args.duration,
    }
    angle_config = upper_angle_config() if args.upper_angle else None
    if angle_config is not None:
        (output / "upper_angle_sensor.json").write_text(
            json.dumps(angle_config, indent=2) + "\n"
        )
    if not args.generate_only:
        with angle_recorder(angle_config) as (feed, samples):
            messages = capture(output, sensors, args.duration, args.proof_mass_kg, feed)
        result = report(
            output,
            result,
            messages,
            args.duration,
            args.compare_against,
            samples if angle_config is not None else None,
        )
    (output / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result, indent=2))
    return 0 if result.get("passed", True) else 1


if __name__ == "__main__":
    sys.exit(main())
