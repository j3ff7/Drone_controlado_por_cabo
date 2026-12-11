"""Compare collected tether geometry and tension with contact-aware theory."""

import argparse
import csv
import json
import math
import re
import statistics
from pathlib import Path

from drone_sim.catenary import (
    ENDPOINT_SLOPES_DEG,
    LINEAR_DENSITY_KG_M,
    catenary_waypoints,
    theoretical_cable_point_from_drone,
    theoretical_drone_tension_n,
    theoretical_support_tension_n,
)


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def mean(values):
    return statistics.fmean(values) if values else math.nan


def circular_mean(values):
    if not values:
        return math.nan
    return math.atan2(mean([math.sin(v) for v in values]),
                      mean([math.cos(v) for v in values]))


def distance(first, second):
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(first, second)))


def parse_points(row, path):
    try:
        points = json.loads(row["cable_points_json"])
        points = [tuple(float(value) for value in point) for point in points]
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        raise ValueError(
            f"{path}: Missing or invalid cable_points_json. "
            "Record the data with the updated collector."
        ) from error
    if len(points) < 4 or any(len(point) != 3 for point in points):
        raise ValueError(f"{path}: the sample must contain 3D tether points.")
    return points


def analyze_pose(path, waypoint, stabilization_s, support_reference):
    with path.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    if not rows:
        raise ValueError(f"CSV vazio: {path}")

    t0 = float(rows[0]["time_s"])
    rows = [
        row for row in rows
        if float(row["time_s"]) - t0 >= stabilization_s
    ]
    if len(rows) < 2:
        raise ValueError(
            f"{path}: fewer than two samples after a stabilization period of "
            f"{stabilization_s:.1f} s."
        )

    shape_errors = []
    measured_lengths = []
    measured_root_angles = []
    anchor_forces = []
    tip_forces = []
    anchor_ages = []
    tip_ages = []
    support_drifts = []

    for row in rows:
        points = parse_points(row, path)
        cumulative = [0.0]
        for first, second in zip(points, points[1:]):
            cumulative.append(cumulative[-1] + distance(first, second))
        measured_lengths.append(cumulative[-1])

        for arc, measured_point in zip(cumulative, points):
            theoretical_point = theoretical_cable_point_from_drone(
                arc,
                waypoint,
            )
            shape_errors.append(distance(measured_point, theoretical_point))

        measured_root_angles.append(
            (float(row["alpha_d_rad"]), float(row["beta_d_rad"]))
        )
        anchor_forces.append(float(row["anchor_force_norm"]))
        tip_forces.append(float(row["tip_force_norm"]))
        sample_time = float(row["time_s"])
        anchor_ages.append(
            abs(sample_time - float(row["anchor_sensor_time_s"]))
        )
        tip_ages.append(
            abs(sample_time - float(row["tip_sensor_time_s"]))
        )
        support_position = tuple(
            float(row[f"support_pose_{axis}"]) for axis in "xyz"
        )
        support_drifts.append(distance(support_position, support_reference))

    expected_slope = -math.radians(waypoint["endpoint_slope_deg"])
    root_beta_error = [
        abs(beta - expected_slope)
        for _, beta in measured_root_angles
    ]
    expected_force = theoretical_drone_tension_n(waypoint)
    expected_support_force = theoretical_support_tension_n(waypoint)
    measured_anchor_mean = mean(anchor_forces)
    measured_tip_mean = mean(tip_forces)

    return {
        "pose": waypoint["pose"],
        "target_slope_deg": waypoint["endpoint_slope_deg"],
        "samples": len(rows),
        "free_length_theory_m": waypoint["free_length_m"],
        "supported_length_theory_m": waypoint["supported_length_m"],
        "cable_length_measured_mean_m": mean(measured_lengths),
        "shape_rms_error_m": math.sqrt(mean([e * e for e in shape_errors])),
        "shape_max_error_m": max(shape_errors),
        "alpha_root_measured_circular_mean_deg": math.degrees(
            circular_mean([angle[0] for angle in measured_root_angles])
        ),
        "beta_root_measured_mean_deg": math.degrees(
            mean([angle[1] for angle in measured_root_angles])
        ),
        "beta_root_abs_error_mean_deg": math.degrees(mean(root_beta_error)),
        "anchor_force_measured_mean_N": measured_anchor_mean,
        "anchor_force_theory_N": expected_force,
        "anchor_force_error_pct": (
            100.0 * (measured_anchor_mean - expected_force) / expected_force
        ),
        "tip_force_measured_mean_N": measured_tip_mean,
        "tip_force_theory_N": expected_support_force,
        "tip_force_error_pct": (
            100.0 * (measured_tip_mean - expected_support_force)
            / expected_support_force
        ),
        "anchor_time_offset_mean_ms": 1000.0 * mean(anchor_ages),
        "tip_time_offset_mean_ms": 1000.0 * mean(tip_ages),
        "support_drift_max_m": max(support_drifts),
    }


def mission_pose_files(directory):
    pattern = re.compile(r"^pose_(\d{2})(?:_visit_\d{2})?\.csv$")
    found = {}
    for path in directory.glob("pose_*.csv"):
        match = pattern.fullmatch(path.name)
        if match:
            pose = int(match.group(1))
            found.setdefault(pose, []).append(path)
    return [(pose, path) for pose in sorted(found) for path in found[pose]]


def validate_mission(directory, output, stabilization_s):
    waypoints = catenary_waypoints()
    files = mission_pose_files(directory)
    if not files:
        raise FileNotFoundError(f"No pose_XX.csv files found in {directory}")

    # Compare support drift against its first observed position.
    first_pose_path = files[0][1]
    with first_pose_path.open(newline="", encoding="utf-8") as source:
        first_pose_rows = list(csv.DictReader(source))
    if not first_pose_rows:
        raise ValueError(f"CSV vazio: {first_pose_path}")
    first_time = float(first_pose_rows[0]["time_s"])
    baseline_row = next(
        (
            row for row in first_pose_rows
            if float(row["time_s"]) - first_time >= stabilization_s
        ),
        None,
    )
    if baseline_row is None:
        raise ValueError(
            f"{first_pose_path}: no samples after a stabilization period of "
            f"{stabilization_s:.1f} s."
        )
    support_reference = tuple(
        float(baseline_row[f"support_pose_{axis}"]) for axis in "xyz"
    )

    rows = []
    for pose_number, path in files:
        if pose_number < 1 or pose_number > len(waypoints):
            raise ValueError(f"Pose is outside the theoretical test plan: {path.name}")
        result = analyze_pose(
            path,
            waypoints[pose_number - 1],
            stabilization_s,
            support_reference,
        )
        result["source_file"] = path.name
        rows.append(result)

    fields = [
        "source_file", "pose", "target_slope_deg", "samples",
        "free_length_theory_m", "supported_length_theory_m",
        "cable_length_measured_mean_m", "shape_rms_error_m",
        "shape_max_error_m", "alpha_root_measured_circular_mean_deg",
        "beta_root_measured_mean_deg", "beta_root_abs_error_mean_deg",
        "anchor_force_measured_mean_N", "anchor_force_theory_N",
        "anchor_force_error_pct", "tip_force_measured_mean_N",
        "tip_force_theory_N", "tip_force_error_pct",
        "anchor_time_offset_mean_ms", "tip_time_offset_mean_ms",
        "support_drift_max_m",
    ]
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as target:
        writer = csv.DictWriter(target, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    print("=== Comparison with the fixed-post catenary ===")
    print(
        "Pose | shape RMS error | beta error | drone force measured/theory | "
        "tip force measured/theory | post displacement"
    )
    for row in rows:
        print(
            f"{row['pose']:02d} | "
            f"{row['shape_rms_error_m']:.4f} m | "
            f"{row['beta_root_abs_error_mean_deg']:.2f}° | "
            f"{row['anchor_force_measured_mean_N']:.4f}/"
            f"{row['anchor_force_theory_N']:.4f} N "
            f"({row['anchor_force_error_pct']:+.1f}%) | "
            f"{row['tip_force_measured_mean_N']:.4f}/"
            f"{row['tip_force_theory_N']:.4f} N "
            f"({row['tip_force_error_pct']:+.1f}%) | "
            f"{row['support_drift_max_m']:.4f} m"
        )
    print(f"Detailed results: {output}")
    print(
        f"Theoretical linear density: {LINEAR_DENSITY_KG_M:.3f} kg/m; "
        f"theoretical poses: {len(ENDPOINT_SLOPES_DEG)}."
    )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Compare link positions and drone-side tension against "
            "theoretical catenaries attached to a fixed post."
        )
    )
    parser.add_argument("mission_dir", type=Path)
    parser.add_argument(
        "--stabilization", type=float, default=5.0,
        help="Initial seconds discarded per pose (default: 5).",
    )
    parser.add_argument("-o", "--output", type=Path, default=None)
    args = parser.parse_args()
    if args.stabilization < 0.0:
        parser.error("Stabilization time cannot be negative.")
    output = args.output or args.mission_dir / "catenary_validation.csv"
    validate_mission(args.mission_dir, output, args.stabilization)


if __name__ == "__main__":
    main()
