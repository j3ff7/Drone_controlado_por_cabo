"""Compare several link resolutions to an ideal static catenary."""

import argparse
from bisect import bisect_left
from collections import defaultdict
import csv
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import sys
import uuid
import xml.etree.ElementTree as ET

from drone_sim.tether_angle_geometry import Pose, angles_deg, measure_direction, rotate
from drone_sim.tether_sdf_frames import neutral_segment_frames

from hanging_tether_tension import PACKAGE, add, add_world_control


LOWER = (0.0, 0.0, 1.10)
UPPER = (2.0, 0.0, 1.75)
LENGTH = 2.40
DENSITY = 0.04
GRAVITY = 9.81
STEP = 0.001
WINDOW = 5.0
WORLD = "catenary_benchmark"


def catenary(lower, upper):
    """Solve the ideal uniform catenary from the actually measured endpoints."""
    dx, dy, rise = (b - a for a, b in zip(lower, upper))
    span = math.hypot(dx, dy)
    if not 0 < span or math.hypot(span, rise) >= LENGTH:
        raise ValueError("The two points do not define a slack nonvertical catenary.")
    horizontal_arc = math.sqrt(LENGTH**2 - rise**2)
    target = horizontal_arc / span
    lo, hi = 0.0, 1.0
    while math.sinh(hi) / hi < target:
        hi *= 2
    for _ in range(65):
        m = (lo + hi) / 2
        if math.sinh(m) / m < target:
            lo = m
        else:
            hi = m
    half = (lo + hi) / 2
    a = span / (2 * half)
    u0 = math.asinh(rise / horizontal_arc) - half
    u1 = u0 + 2 * half
    ex, ey = dx / span, dy / span
    horizontal_force = DENSITY * GRAVITY * a
    tangents = [(sign * ex / math.cosh(u), sign * ey / math.cosh(u), sign * math.tanh(u))
                for sign, u in ((1, u0), (-1, u1))]
    tensions = [horizontal_force * math.cosh(u) for u in (u0, u1)]

    def point(s):
        u = math.asinh(math.sinh(u0) + s / a)
        x = a * (u - u0)
        return (lower[0] + x * ex, lower[1] + x * ey,
                lower[2] + a * (math.cosh(u) - math.cosh(u0)))

    return point, tangents, tensions


def prepare(output, count):
    """Keep the flight cable's geometry and joints, adding two elevated supports."""
    params = json.loads(
        (PACKAGE / "tether_package/parameters/tether_parameters_catenary.json").read_text()
    )
    params.update(num_links=count, length=LENGTH / count, linear_density=DENSITY,
                  arch_upward=False, fix_tip=True, kinematic_tip=False,
                  attachment_x=UPPER[0], attachment_y=UPPER[1],
                  attachment_z=UPPER[2] - LOWER[2])
    param_file = output / "parameters.json"
    param_file.write_text(json.dumps(params, indent=2) + "\n")
    generated = output / "generated"
    subprocess.run([sys.executable, str(PACKAGE / "models/build_tether.py"), "--parameters",
                    str(param_file), "--output-dir", str(generated)],
                   check=True, capture_output=True, text=True)
    cable = ET.parse(generated / "model.sdf").find("model")
    neutral_segment_frames(cable)
    cable.remove(cable.find("plugin"))
    cable.set("canonical_link", "tether_root")
    add(cable, "pose", f"0 0 {LOWER[2]} 0 0 0")
    bottom = add(cable, "joint", name="lower_fixed", type="fixed")
    add(bottom, "parent", "world")
    add(bottom, "child", "tether_root")
    # Use the existing root and tip force-torque transducers.
    for tag in ("joint_1", "tip_joint"):
        settings = add(cable.find(f"joint[@name='{tag}']/sensor"), "force_torque")
        add(settings, "frame", "child")
        add(settings, "measure_direction", "child_to_parent")
    fixture = add(cable, "plugin", name="catenary_benchmark::Support",
                  filename="libCatenarySupport.so")
    add(fixture, "target", " ".join(map(str, UPPER)))
    add(fixture, "segments", str(count))
    add(fixture, "output", str(output))

    tree = ET.parse(PACKAGE / "worlds/rover_orbit.sdf")
    world = tree.find("world")
    world.set("name", WORLD)
    world.remove(world.find("include"))
    world.remove(world.find("model[@name='orbit_anchor']"))
    world.find("physics/max_step_size").text = str(STEP)
    # Disable pacing for an uncapped compute-throughput measurement.
    world.find("physics/real_time_factor").text = "0"
    add(world, "gravity", f"0 0 {-GRAVITY}")
    add(world, "plugin", filename="gz-sim-forcetorque-system",
        name="gz::sim::systems::ForceTorque")
    gui = world.find("gui")
    gui.find("plugin[@filename='MinimalScene']/camera_pose").text = "1 -4 2.6 0 0.25 1.57"
    add_world_control(gui)
    for index, (x, y, z) in enumerate((LOWER, UPPER)):
        support = add(world, "model", name=f"support_{index}")
        add(support, "pose", f"{x} {y} 0 0 0 0")
        add(support, "static", "true")
        visual = add(add(support, "link", name="fixture"), "visual", name="post")
        add(visual, "pose", f"0 0 {z/2} 0 0 0")
        cylinder = add(add(visual, "geometry"), "cylinder")
        add(cylinder, "radius", "0.02")
        add(cylinder, "length", str(z))
    world.append(cable)
    ET.register_namespace("gz", "http://gazebosim.org/schema")
    ET.indent(tree)
    tree.write(output / "world.sdf", encoding="utf-8", xml_declaration=True)
    segments = [link for link in cable.findall("link") if link.get("name").startswith("segment_")]
    mass = sum(float(link.findtext("inertial/mass")) for link in segments)
    if not math.isclose(mass, DENSITY * LENGTH, abs_tol=1e-9):
        raise ValueError(f"N={count} hit the minimum segment mass; actual mass is {mass:g} kg.")
    return {"links": count, "cable_joints": count + 1, "fixture_joints": 1,
            "length_m": LENGTH, "mass_kg": mass, "link_mass_kg": mass / count,
            "tip_mass_kg": float(cable.findtext("link[@name='tether_tip']/inertial/mass")),
            "step_s": STEP, "lower_target_m": LOWER, "upper_target_m": UPPER}


def normalized(vector):
    n = math.hypot(*vector)
    return tuple(x / n for x in vector)


def angle(direction):
    return angles_deg(direction)


def measure_forces(output, times, frames, positions):
    """Transform the two transducer vectors and pair them on Gazebo time."""
    by_end = {}
    for name, index, step, force_sign in (("lower", 0, 1, -1), ("upper", -1, -2, 1)):
        samples = {}
        with (output / f"{name}_wrench.csv").open() as file:
            for row in csv.DictReader(file):
                time = float(row["sim_s"])
                if not times[0] <= time <= times[-1]:
                    continue
                j = bisect_left(times, time)
                k = min((j, max(0, j-1)), key=lambda i: abs(time - times[i]))
                pose = frames[times[k]][index]
                quaternion = tuple(pose[f"q{a}"] for a in "xyzw")
                measured = tuple(float(row[f"f{a}_n"]) for a in "xyz")
                reaction = rotate(quaternion, tuple(force_sign * x for x in measured))
                p = positions[k]
                tangent = normalized(tuple(b-a for a, b in zip(p[index], p[step])))
                axial = -sum(a*b for a, b in zip(reaction, tangent))
                samples[time] = (reaction, axial)
        by_end[name] = samples
    paired = sorted(by_end["lower"].keys() & by_end["upper"].keys())
    if len(paired) < 20:
        raise RuntimeError("Missing synchronized forces from the two terminal transducers.")
    residual = []
    with (output / "equilibrium.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("sim_s", "lower_axial_n", "upper_axial_n", "balance_x_n",
                         "balance_y_n", "balance_z_n"))
        for time in paired:
            f0, t0 = by_end["lower"][time]
            f1, t1 = by_end["upper"][time]
            net = (f0[0]+f1[0], f0[1]+f1[1], f0[2]+f1[2]-DENSITY*LENGTH*GRAVITY)
            residual.append(net)
            writer.writerow((time, t0, t1, *net))
    return {
        "paired_wrench_samples": len(paired),
        "measured_tension_n": [statistics.mean(by_end[end][t][1] for t in paired)
                               for end in ("lower", "upper")],
        "force_residual_mean_n": tuple(map(statistics.mean, zip(*residual))),
        "force_residual_rms_n": math.sqrt(statistics.mean(sum(x*x for x in r) for r in residual)),
    }


def analyze(output, config, duration):
    """Use the last five seconds for geometry, equilibria and wall-clock throughput."""
    frames = defaultdict(list)
    min_z = math.inf
    with (output / "samples.csv").open() as file:
        for row in csv.DictReader(file):
            r = {k: float(v) for k, v in row.items()}
            min_z = min(min_z, r["z_m"])
            if r["sim_s"] >= duration - WINDOW:
                frames[r["sim_s"]].append(r)
    complete_indices = list(range(config["links"] + 1))
    times = sorted(t for t, rows in frames.items()
                   if [int(row["vertex"]) for row in rows] == complete_indices)
    if len(times) < 20 or times[-1] < duration - 0.2:
        raise RuntimeError("No complete terminal measurement window.")
    positions = [
        [tuple(row[f"{axis}_m"] for axis in "xyz") for row in frames[t]] for t in times
    ]
    mean_profile = [tuple(map(statistics.mean, zip(*points))) for points in zip(*positions)]
    points, ideal_directions, expected_force = catenary(mean_profile[0], mean_profile[-1])
    directions = [
        normalized(tuple(statistics.mean(component) for component in zip(*(
            measure_direction(Pose(frame[i]), frame[i], frame[j])[1] for frame in positions
        ))))
        for i, j in ((0, 1), (-1, -2))
    ]
    ds = LENGTH / config["links"]
    ideal_secants = [measure_direction(Pose(x), x, y)[1]
                     for x, y in ((points(0), points(ds)),
                                  (points(LENGTH), points(LENGTH - ds)))]
    errors = []
    with (output / "profile.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("s_m", "x_m", "y_m", "z_m", "ideal_x_m", "ideal_y_m", "ideal_z_m"))
        for index, p in enumerate(mean_profile):
            s = LENGTH * index / config["links"]
            ref = points(s)
            errors.append(math.dist(p, ref))
            writer.writerow((s, *p, *ref))
    reference_profile = [points(i * ds) for i in range(config["links"] + 1)]
    sample_shapes = [math.sqrt(statistics.mean(math.dist(p, ref)**2
                     for p, ref in zip(frame, reference_profile))) for frame in positions]
    support_force = tuple(statistics.mean(frames[t][0][f"f{a}_n"] for t in times) for a in "xyz")
    axial = -sum(a * b for a, b in zip(support_force, directions[1]))
    equilibrium = measure_forces(output, times, frames, positions)
    motion = max(math.dist(p, mean) for frame in positions
                 for p, mean in zip(frame, mean_profile))
    return {
        **config,
        **equilibrium,
        "status": "complete",
        "window_samples": len(times),
        "rtf": (times[-1] - times[0]) / (frames[times[-1]][0]["wall_s"]
                                        - frames[times[0]][0]["wall_s"]),
        "shape_rms_m": math.sqrt(statistics.mean(e**2 for e in errors)),
        "shape_max_m": max(errors),
        "instantaneous_shape_rms_max_m": max(sample_shapes),
        "min_clearance_m": min_z - 0.003,
        "max_settling_motion_m": motion,
        "settled_under_2mm": motion < 0.002,
        "lower_drift_m": max(math.dist(frame[0], LOWER) for frame in positions),
        "upper_target_error_m": math.dist(mean_profile[-1], UPPER),
        "upper_drift_m": max(math.dist(frame[-1], mean_profile[-1]) for frame in positions),
        "saturation_fraction": statistics.mean(frames[t][0]["saturated"] for t in times),
        "ideal_tension_n": expected_force,
        "angles_deg": [angle(v) for v in directions],
        "ideal_angles_deg": [angle(v) for v in ideal_directions],
        "ideal_one_link_secant_deg": [angle(v) for v in ideal_secants],
        "upper_external_axial_n": axial,
        "upper_external_force_world_n": support_force,
    }


def save_summary(path, config, duration, failure=None):
    try:
        if failure:
            raise RuntimeError(failure)
        summary = analyze(path, config, duration)
    except (RuntimeError, OSError, ValueError) as error:
        summary = {**config, "status": "failed", "error": str(error)}
    (path / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return dict(summary, run=path.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--plugin-dir", type=Path, default=Path("build/catenary_benchmark"))
    parser.add_argument("--links", type=int, nargs="+", default=[30, 60, 90])
    parser.add_argument("--duration", type=float, default=40.0)
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--analyze-only", action="store_true",
                        help="Reanalyze a completed campaign with the original --duration.")
    args = parser.parse_args()
    if (not math.isfinite(args.duration) or args.duration < WINDOW + 1 or args.repeats < 1
            or len(set(args.links)) != len(args.links)
            or not all(3 <= n <= 96 for n in args.links)):
        parser.error("use distinct link counts from 3 to 96, and at least six seconds per run")
    if args.analyze_only:
        path = args.output / "summary.json"
        previous = json.loads(path.read_text())
        for record in previous:
            if record["status"] == "complete":
                run = args.output / record["run"]
                config = prepare_metadata(record, record.get("duration_s", args.duration))
                record.update(save_summary(run, config, config["duration_s"]))
        path.write_text(json.dumps(previous, indent=2) + "\n")
        return int(any(record["status"] != "complete" for record in previous))
    if not (args.plugin_dir / "libCatenarySupport.so").is_file():
        parser.error("build CatenarySupport first; see docs/STATIC_CATENARY_BENCHMARK.md")
    args.output.mkdir(parents=True)
    records = []
    for count in args.links:
        for index in range(args.repeats):
            path = (args.output / f"n{count:02d}_r{index + 1}").resolve()
            path.mkdir()
            config = prepare(path, count)
            config["duration_s"] = args.duration
            env = dict(os.environ, GZ_PARTITION="catenary_" + uuid.uuid4().hex,
                       GZ_SIM_SYSTEM_PLUGIN_PATH=str(args.plugin_dir.resolve()))
            failure = None
            try:
                with (path / "gazebo.log").open("w") as log:
                    result = subprocess.run(
                        ["gz", "sim", "--force-version", "7", "-s", "-r", "--iterations",
                         str(round(args.duration / STEP)), str(path / "world.sdf")],
                        env=env, stdout=log, stderr=subprocess.STDOUT, timeout=240, check=False,
                    )
                if result.returncode:
                    failure = f"Gazebo exit {result.returncode}; see gazebo.log"
            except subprocess.TimeoutExpired:
                failure = "Gazebo exceeded 240 wall seconds; see gazebo.log."
            records.append(save_summary(path, config, args.duration, failure))
            print(json.dumps(records[-1]), flush=True)
    (args.output / "summary.json").write_text(json.dumps(records, indent=2) + "\n")
    return int(any(row["status"] != "complete" for row in records))


def prepare_metadata(record, duration):
    """Reuse only the fixture metadata, never stale metrics, on reanalysis."""
    keys = ("links", "cable_joints", "fixture_joints", "length_m", "mass_kg",
            "link_mass_kg", "tip_mass_kg", "step_s", "lower_target_m", "upper_target_m")
    return {**{key: record[key] for key in keys}, "duration_s": duration}


if __name__ == "__main__":
    raise SystemExit(main())
