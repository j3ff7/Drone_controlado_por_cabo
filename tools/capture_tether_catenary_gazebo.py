#!/usr/bin/env python3
"""Capture the current tether geometry from a running Gazebo simulation.

This tool is observational: it reads Gazebo Transport topics and never writes
to the SDF/model/plugin baseline.
"""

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


REPO = Path(__file__).resolve().parents[1]
PACKAGE = REPO / "src" / "pacote_do_drone"
PARAMETERS = PACKAGE / "tether_package" / "parameters" / "tether_parameters.json"
PX4_WORLD = REPO / "px4" / "PX4-Autopilot" / "Tools" / "simulation" / "gz" / "worlds" / "default.sdf"
BASELINE_FILES = (
    PACKAGE / "models" / "build_tether.py",
    PARAMETERS,
    PACKAGE / "models" / "models_sim" / "cabo" / "model.sdf",
    PACKAGE / "models" / "models_sim" / "x500_cabo" / "model.sdf",
    PACKAGE / "models" / "models_sim" / "rover_mecanum" / "model.sdf",
    PACKAGE / "gz_plugins" / "TetherAngleSensor.cc",
    PACKAGE / "gz_plugins" / "TetherGeometry.hh",
)


def run(command: list[str], timeout: float = 15.0) -> str:
    result = subprocess.run(
        command, cwd=REPO, text=True, capture_output=True, timeout=timeout
    )
    if result.returncode:
        raise RuntimeError(
            f"Command failed ({result.returncode}): {' '.join(command)}\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
        )
    return result.stdout


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def git(*args: str) -> str:
    return run(["git", *args]).strip()


def brace_blocks(text: str, token: str) -> list[str]:
    blocks: list[str] = []
    cursor = 0
    while True:
        start = text.find(token, cursor)
        if start < 0:
            return blocks
        opening = text.find("{", start)
        depth = 0
        for index in range(opening, len(text)):
            if text[index] == "{":
                depth += 1
            elif text[index] == "}":
                depth -= 1
                if depth == 0:
                    blocks.append(text[start : index + 1])
                    cursor = index + 1
                    break
        else:
            return blocks


def parse_vector(block: str, field: str) -> tuple[float, float, float] | None:
    match = re.search(rf"{re.escape(field)}\s*\{{(.*?)\}}", block, re.DOTALL)
    if not match:
        return None
    values = {}
    for axis in "xyz":
        axis_match = re.search(
            rf"(?:^|\s){axis}:\s*([-+0-9.eE]+)", match.group(1)
        )
        values[axis] = float(axis_match.group(1)) if axis_match else 0.0
    return values["x"], values["y"], values["z"]


def parse_poses(text: str) -> dict[str, tuple[float, float, float]]:
    poses = {}
    for block in brace_blocks(text, "pose {"):
        name_match = re.search(r'name:\s*"([^"]+)"', block)
        position = parse_vector(block, "position")
        if name_match and position is not None:
            poses[name_match.group(1)] = position
    return poses


def choose_pose(
    poses: dict[str, tuple[float, float, float]], suffix: str
) -> tuple[float, float, float]:
    candidates = [
        (name, value)
        for name, value in poses.items()
        if name == suffix or name.endswith(f"::{suffix}")
    ]
    if not candidates:
        available = "\n".join(sorted(poses))
        raise KeyError(f"Pose '{suffix}' not found. Available poses:\n{available}")
    preferred = [item for item in candidates if "x500_cabo" in item[0]]
    return (preferred or candidates)[0][1]


def detect_pose_topic() -> tuple[str, str]:
    topics = run(["gz", "topic", "-l"])
    matches = re.findall(r"^/world/([^/]+)/pose/info$", topics, re.MULTILINE)
    if not matches:
        raise RuntimeError("No /world/<name>/pose/info topic found. Is Gazebo running?")
    world = "default" if "default" in matches else matches[0]
    return world, f"/world/{world}/pose/info"


def capture_chain(pose_topic: str, segment_count: int) -> list[tuple[float, float, float]]:
    text = run(["gz", "topic", "-e", "-t", pose_topic, "-n", "1"], timeout=20)
    poses = parse_poses(text)
    # The SDF is ordered drone -> rover. Analytical results use terrestrial
    # endpoint -> drone, hence this intentional reversal.
    points = [choose_pose(poses, "ponta_cabo")]
    points.extend(
        choose_pose(poses, f"segment_{index}")
        for index in range(segment_count, 0, -1)
    )
    return points


def cumulative_arc(points: list[tuple[float, float, float]]) -> list[float]:
    arc = [0.0]
    for previous, current in zip(points, points[1:]):
        arc.append(arc[-1] + math.dist(previous, current))
    return arc


def read_world_physics() -> tuple[float, float]:
    text = PX4_WORLD.read_text(encoding="utf-8")
    dt = float(re.search(r"<max_step_size>([^<]+)", text).group(1))
    gravity_match = re.search(r"<gravity>\s*([^<]+)</gravity>", text)
    gravity = abs(float(gravity_match.group(1).split()[2]))
    return dt, gravity


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", required=True)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--sample-period", type=float, default=0.25)
    parser.add_argument("--tangent-window", type=float, default=0.15)
    parser.add_argument("--ground-z", type=float, default=0.0)
    args = parser.parse_args()

    args.run_dir.mkdir(parents=True, exist_ok=True)
    params = json.loads(PARAMETERS.read_text(encoding="utf-8"))
    segment_count = int(params["num_links"])
    world, pose_topic = detect_pose_topic()

    captures = []
    for index in range(args.samples):
        captures.append(capture_chain(pose_topic, segment_count))
        if index + 1 < args.samples:
            time.sleep(args.sample_period)
    points = captures[-1]
    arc = cumulative_arc(points)
    measured_arc = arc[-1]
    if measured_arc <= 0:
        raise RuntimeError("Captured tether has zero arc length.")

    with (args.run_dir / "gazebo_chain.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("s_normalized", "x_m", "y_m", "z_m", "source"))
        for index, (s_value, point) in enumerate(zip(arc, points)):
            source = "ponta_cabo" if index == 0 else f"segment_{segment_count-index+1}"
            writer.writerow((s_value / measured_arc, *point, source))

    endpoint_drift = max(
        math.dist(captures[-1][endpoint], captures[-2][endpoint])
        for endpoint in (0, -1)
    ) if len(captures) > 1 else 0.0
    chain_drift = max(
        math.dist(current, previous)
        for current, previous in zip(captures[-1], captures[-2])
    ) if len(captures) > 1 else 0.0
    dt, gravity = read_world_physics()
    status = git("status", "--short")
    configuration = {
        "case": args.case.upper(),
        "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "gazebo_branch": git("branch", "--show-current"),
        "gazebo_commit": git("rev-parse", "HEAD"),
        "gazebo_worktree_dirty": bool(status),
        "gazebo_effective_baseline_sha256": {
            str(path.relative_to(REPO)): sha256(path) for path in BASELINE_FILES
        },
        "gazebo_parameters": {
            "total_length_m": segment_count * float(params["length"]),
            "segment_count": segment_count,
            "link_length_m": float(params["length"]),
            "linear_density_kg_m": float(params["densidade_linear"]),
            "link_mass_kg": float(params["densidade_linear"]) * float(params["length"]),
            "joint_type": "universal (chain), ball (drone), fixed (rover)",
            "joint_limits_deg": [-float(params["limite_junta_deg"]), float(params["limite_junta_deg"])],
            "drone_attachment": "x500_cabo::base_link <ball> raiz_cabo; segment_1 origin",
            "terrestrial_endpoint": "ponta_cabo <fixed> rover::base_link",
            "gravity_m_s2": gravity,
            "dt_s": dt,
            "collisions": "0.6*segment length, 0.5*segment radius; self_collide=false",
        },
        "measured": {
            "world": world,
            "pose_topic": pose_topic,
            "p_anchor_gz_m": points[0],
            "p_drone_gz_m": points[-1],
            "captured_polyline_length_m": measured_arc,
            "last_sample_endpoint_drift_m": endpoint_drift,
            "last_sample_max_chain_point_drift_m": chain_drift,
            "samples": args.samples,
            "sample_period_s": args.sample_period,
        },
        "matlab": {
            "version": "R2022a (9.12)",
            "reference_path": "/home/lima/MATLAB-Drive-UFMG/research/tether/tether_static",
            "project_path": "MATLAB/gazebo_validation",
            "model": "free-hanging, inextensible, uniform-weight catenary",
        },
        "tension_conversion": {
            "matlab_parameter": "lambda = H/(rho*g)",
            "method": "lambda inferred from measured endpoints and nominal cable length",
            "force_direction_used_as_tangent": False,
        },
        "frame_transformations": {
            "gazebo_world": "ENU: +x east, +y north, +z up",
            "point_order": "terrestrial endpoint to drone",
            "matlab": "same ENU frame; no ENU/NED conversion",
        },
        "analysis": {
            "tangent_window_m": args.tangent_window,
            "ground_z_m": args.ground_z,
            "ground_contact_tolerance_m": 0.01,
            "azimuth": "atan2(t_y,t_x)",
            "elevation": "atan2(t_z,hypot(t_x,t_y))",
        },
    }
    (args.run_dir / "configuration.json").write_text(
        json.dumps(configuration, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Captured {len(points)} points from {pose_topic}")
    print(f"Endpoint drift in final interval: {endpoint_drift:.6g} m")
    print(f"Maximum chain-point drift in final interval: {chain_drift:.6g} m")
    print(f"Run directory: {args.run_dir}")


if __name__ == "__main__":
    main()

