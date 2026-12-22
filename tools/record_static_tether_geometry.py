#!/usr/bin/env python3
"""Record the isolated static-catenary fixture without modifying its model."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
import subprocess
import time
from pathlib import Path

import numpy as np

from capture_tether_catenary_gazebo import choose_pose, parse_poses


REPO = Path(__file__).resolve().parents[1]
PACKAGE = REPO / "src" / "pacote_do_drone"
PARAMETERS = PACKAGE / "tether_package" / "parameters" / "tether_parameters.json"
POSE_TOPIC = "/world/static_catenary/pose/info"
CONSTRAINT_TOPIC = "/static_catenary/upper_constraint"
TETHER_FILES = (
    PACKAGE / "models" / "build_tether.py",
    PARAMETERS,
    PACKAGE / "models" / "models_sim" / "cabo" / "model.sdf",
)


def command(args: list[str], timeout: float = 15.0) -> str:
    result = subprocess.run(args, cwd=REPO, text=True, capture_output=True, timeout=timeout)
    if result.returncode:
        raise RuntimeError(f"Command failed: {' '.join(args)}\n{result.stderr}")
    return result.stdout


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def capture_points(count: int) -> list[tuple[float, float, float]]:
    output = command(["gz", "topic", "-e", "-t", POSE_TOPIC, "-n", "1"], 20)
    poses = parse_poses(output)
    points = [choose_pose(poses, f"segment_{index}") for index in range(1, count + 1)]
    points.append(choose_pose(poses, "ponta_cabo"))
    return points


def constraint_stats() -> tuple[float, float, bool]:
    output = command(
        ["gz", "topic", "-e", "-t", CONSTRAINT_TOPIC, "-n", "1"], 20
    )
    values = {}
    for axis in "xyz":
        match = re.search(rf"(?:^|\s){axis}:\s*([-+0-9.eE]+)", output)
        values[axis] = float(match.group(1)) if match else 0.0
    return values["x"], values["y"], values["z"] > 0.5


def arc_coordinates(points: list[tuple[float, float, float]]) -> np.ndarray:
    values = [0.0]
    for previous, current in zip(points, points[1:]):
        values.append(values[-1] + math.dist(previous, current))
    return np.asarray(values)


def tangent(points: np.ndarray, arc: np.ndarray, window: float, lower: bool) -> np.ndarray:
    selected = points[arc <= window + 1e-12] if lower else points[arc >= arc[-1] - window - 1e-12]
    if len(selected) < 2:
        raise RuntimeError("Tangent window contains fewer than two points")
    _, _, vh = np.linalg.svd(selected - selected.mean(axis=0), full_matrices=False)
    direction = vh[0]
    if np.dot(direction, points[-1] - points[0]) < 0:
        direction = -direction
    return direction / np.linalg.norm(direction)


def angle_record(direction: np.ndarray) -> dict:
    return {
        "t_hat_world": direction.tolist(),
        "azimuth_deg": math.degrees(math.atan2(direction[1], direction[0])),
        "elevation_deg": math.degrees(
            math.atan2(direction[2], math.hypot(direction[0], direction[1]))
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=40)
    parser.add_argument("--sample-period", type=float, default=0.5)
    parser.add_argument("--equilibrium-threshold", type=float, default=1e-4)
    parser.add_argument("--tangent-window", type=float, default=0.15)
    args = parser.parse_args()
    args.run_dir.mkdir(parents=True, exist_ok=True)

    params = json.loads(PARAMETERS.read_text(encoding="utf-8"))
    count = int(params["num_links"])
    samples = []
    for index in range(args.samples):
        samples.append(capture_points(count))
        if index + 1 < args.samples:
            time.sleep(args.sample_period)
    sample_array = np.asarray(samples, dtype=float)
    points = np.mean(sample_array, axis=0)
    deviations = np.linalg.norm(sample_array - points[None, :, :], axis=2)
    max_drift = float(np.max(deviations))
    rms_motion = float(np.sqrt(np.mean(deviations ** 2)))
    upper_motion = float(np.max(deviations[:, -1]))
    arc = arc_coordinates(points)
    upper_error, force, saturated = constraint_stats()

    with (args.run_dir / "gazebo_chain.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("s_normalized", "x_m", "y_m", "z_m", "source"))
        for index, (s_value, point) in enumerate(zip(arc, points)):
            source = f"segment_{index + 1}" if index < count else "ponta_cabo"
            writer.writerow((s_value / arc[-1], *point, source))

    t_anchor = tangent(points, arc, args.tangent_window, True)
    t_upper = tangent(points, arc, args.tangent_window, False)
    gazebo_angles = {
        "anchor": angle_record(t_anchor),
        "upper": angle_record(t_upper),
        "method": "PCA over Gazebo joint-origin points inside the physical window",
        "window_m": args.tangent_window,
        "anchor_links_used": ["segment_1", "segment_2", "segment_3", "segment_4"],
        "upper_links_used": ["segment_48", "segment_49", "segment_50", "ponta_cabo"],
        "direction": "lower physical anchor to upper attachment",
        "frame": "Gazebo world ENU",
    }
    (args.run_dir / "gazebo_angles.json").write_text(
        json.dumps(gazebo_angles, indent=2) + "\n", encoding="utf-8"
    )

    rho = float(params["densidade_linear"])
    gravity = 9.8
    t0 = 2.0
    horizontal_span = 1.5
    vertical_span = 2.0
    lam = t0 / (rho * gravity)
    x0 = horizontal_span / 2 - lam * math.asinh(
        vertical_span / (2 * lam * math.sinh(horizontal_span / (2 * lam)))
    )
    matlab_length = lam * (
        math.sinh((horizontal_span - x0) / lam) - math.sinh(-x0 / lam)
    )
    configuration = {
        "gazebo_baseline": {
            "branch": command(["git", "branch", "--show-current"]).strip(),
            "commit": command(["git", "rev-parse", "HEAD"]).strip(),
            "tether_model_modified_by_fixture": False,
            "tether_sha256": {
                str(path.relative_to(REPO)): sha256(path) for path in TETHER_FILES
            },
        },
        "test_fixture": {
            "lower_anchor_m": [0.0, 0.0, 0.0],
            "upper_anchor_target_m": [0.0, 1.5, 2.0],
            "upper_endpoint_measured_m": points[-1].tolist(),
            "endpoint_distance_target_m": 2.5,
            "upper_constraint": "ramped translational spring-damper; no orientation torque",
            "stiffness_N_m": 500.0,
            "damping_N_s_m": 7.0,
            "max_force_N": 6.0,
            "ramp_duration_s": 30.0,
        },
        "matlab": {
            "horizontal_tension_N": t0,
            "T0_definition": "constant horizontal component H of tether tension",
            "original_linear_density_kg_m": 0.0604,
            "adapted_linear_density_kg_m": rho,
            "anchor_original_m": [0.0, 2.9361, 1.35956],
            "upper_original_m": [0.0, 4.4361, 3.35956],
            "translation_applied_m": [0.0, -2.9361, -1.35956],
            "derived_arc_length_at_T0_m": matlab_length,
        },
        "gazebo": {
            "total_length_m": count * float(params["length"]),
            "segment_count": count,
            "link_length_m": float(params["length"]),
            "linear_density_kg_m": rho,
            "link_mass_kg": rho * float(params["length"]),
            "joint_type": "universal",
            "joint_limits_deg": [-float(params["limite_junta_deg"]), float(params["limite_junta_deg"])],
            "gravity_m_s2": gravity,
            "dt_s": 0.004,
            "captured_polyline_length_m": float(arc[-1]),
        },
        "static_equilibrium": {
            "maximum_chain_drift_m": max_drift,
            "rms_chain_motion_m": rms_motion,
            "maximum_upper_motion_m": upper_motion,
            "upper_target_error_m": upper_error,
            "constraint_force_N": force,
            "constraint_saturated": saturated,
            "status": "stable" if max_drift < args.equilibrium_threshold else "oscillatory",
            "equilibrium_threshold_m": args.equilibrium_threshold,
            "observation_samples": args.samples,
            "observation_period_s": args.sample_period,
        },
        "analysis": {
            "tangent_window_m": args.tangent_window,
            "angle_convention": "az=atan2(ty,tx), el=atan2(tz,hypot(tx,ty))",
            "curve_parameter": "normalized arc length",
        },
    }
    (args.run_dir / "configuration.json").write_text(
        json.dumps(configuration, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Maximum chain drift: {max_drift:.6g} m")
    print(f"RMS chain motion: {rms_motion:.6g} m")
    print(f"Upper target error: {upper_error:.6g} m")
    print(f"Constraint force: {force:.6g} N (saturated={saturated})")
    print(f"Results: {args.run_dir}")


if __name__ == "__main__":
    main()

