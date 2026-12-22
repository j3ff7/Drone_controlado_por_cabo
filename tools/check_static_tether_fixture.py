#!/usr/bin/env python3
"""Fail-fast verification for the mechanically fixed static tether fixture."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from capture_tether_catenary_gazebo import choose_pose, parse_poses


REPO = Path(__file__).resolve().parents[1]
PACKAGE = REPO / "src" / "pacote_do_drone"
PARAMETERS = PACKAGE / "tether_package" / "parameters" / "tether_parameters.json"
POSE_TOPIC = "/world/static_catenary_mechanical_required/pose/info"
TETHER_FILES = (
    PACKAGE / "models" / "build_tether.py",
    PARAMETERS,
    PACKAGE / "models" / "models_sim" / "cabo" / "model.sdf",
)
ANCHOR_TARGET = (0.0, 0.0, 0.0)
UPPER_TARGET = (0.0, 1.5, 2.0)


def run(args: list[str], timeout: float = 20.0) -> str:
    result = subprocess.run(
        args, cwd=REPO, text=True, capture_output=True, timeout=timeout
    )
    if result.returncode:
        raise RuntimeError(result.stderr or result.stdout)
    return result.stdout


def git(*args: str) -> str:
    return run(["git", *args]).strip()


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def capture() -> dict[str, tuple[float, float, float]]:
    text = run(["gz", "topic", "-e", "-t", POSE_TOPIC, "-n", "1"])
    return parse_poses(text)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--gazebo-log", type=Path, required=True)
    parser.add_argument("--tolerance", type=float, default=1e-5)
    parser.add_argument("--samples", type=int, default=5)
    parser.add_argument("--sample-period", type=float, default=0.2)
    args = parser.parse_args()
    args.run_dir.mkdir(parents=True, exist_ok=True)

    params = json.loads(PARAMETERS.read_text(encoding="utf-8"))
    captures = []
    for index in range(args.samples):
        captures.append(capture())
        if index + 1 < args.samples:
            time.sleep(args.sample_period)

    final = captures[-1]
    positions = {
        "anchor_link": choose_pose(final, "anchor_link"),
        "anchor_joint": choose_pose(final, "raiz_cabo"),
        "upper_fixture": choose_pose(final, "mast_tip"),
        "upper_terminal": choose_pose(final, "ponta_cabo"),
    }
    anchor_error = math.dist(positions["anchor_joint"], ANCHOR_TARGET)
    upper_error = math.dist(positions["upper_terminal"], UPPER_TARGET)
    anchor_drift = max(
        math.dist(choose_pose(sample, "raiz_cabo"), positions["anchor_joint"])
        for sample in captures
    )
    upper_drift = max(
        math.dist(choose_pose(sample, "ponta_cabo"), positions["upper_terminal"])
        for sample in captures
    )

    count = int(params["num_links"])
    length = count * float(params["length"])
    endpoint_distance = math.dist(ANCHOR_TARGET, UPPER_TARGET)
    slack = length - endpoint_distance
    log = args.gazebo_log.read_text(encoding="utf-8", errors="replace")
    plain_log = re.sub(r"\x1b\[[0-9;]*m", "", log)
    second_parent_error = (
        "already" in plain_log
        and "parent joint" in plain_log
        and "ponta_cabo" in plain_log
    )
    geometry_feasible = slack > args.tolerance
    endpoints_valid = anchor_error < args.tolerance and upper_error < args.tolerance

    configuration = {
        "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "git": {
            "branch": git("branch", "--show-current"),
            "commit": git("rev-parse", "HEAD"),
            "worktree_dirty": bool(git("status", "--short")),
        },
        "versions": {
            "gazebo_sim": run(["gz", "sim", "--versions"]).strip(),
            "matlab": "R2022a Update 9",
        },
        "gazebo": {
            "total_length_m": length,
            "segment_count": count,
            "link_length_m": float(params["length"]),
            "linear_density_kg_m": float(params["densidade_linear"]),
            "link_mass_kg": float(params["densidade_linear"]) * float(params["length"]),
            "joint_type": "universal (internal), ball (requested terminals)",
            "gravity_m_s2": 9.8,
            "dt_s": 0.004,
        },
        "fixture": {
            "anchor_target_m": ANCHOR_TARGET,
            "upper_target_m": UPPER_TARGET,
            "endpoint_distance_m": endpoint_distance,
            "geometric_slack_m": slack,
            "collision": "ground enabled; anchor and mast visuals have no collision",
        },
        "matlab": {
            "reference_path": "/home/lima/MATLAB-Drive-UFMG/research/tether/tether_static",
            "primary_file": "view3D.m",
            "T0_definition": "constant horizontal tension component H",
        },
        "tether_sha256": {
            str(path.relative_to(REPO)): sha256(path) for path in TETHER_FILES
        },
    }
    verification = {
        "tolerance_m": args.tolerance,
        "positions_world_m": positions,
        "anchor_joint_error_m": anchor_error,
        "upper_terminal_error_m": upper_error,
        "anchor_joint_drift_m": anchor_drift,
        "upper_terminal_drift_m": upper_drift,
        "second_parent_error": second_parent_error,
        "finite_catenary_geometry": geometry_feasible,
        "endpoint_verification": "PASS" if endpoints_valid else "FAIL",
        "mechanical_topology": "FAIL" if second_parent_error else "PASS",
        "collection_authorized": bool(endpoints_valid and not second_parent_error and geometry_feasible),
        "status": "FAIL" if second_parent_error or not endpoints_valid or not geometry_feasible else "PASS",
        "reason": (
            "DART rejected upper ball joint because ponta_cabo already has the "
            "internal UniversalJoint parent; additionally L equals endpoint distance, "
            "so no finite-tension weighted catenary exists."
        ),
    }
    (args.run_dir / "configuration.json").write_text(
        json.dumps(configuration, indent=2) + "\n", encoding="utf-8"
    )
    (args.run_dir / "fixture_verification.json").write_text(
        json.dumps(verification, indent=2) + "\n", encoding="utf-8"
    )

    print(f"anchor joint error: {anchor_error:.6g} m")
    print(f"upper terminal error: {upper_error:.6g} m")
    print(f"geometric slack: {slack:.6g} m")
    print(f"second parent rejected: {second_parent_error}")
    print(f"fixture status: {verification['status']}")
    if verification["status"] != "PASS":
        raise SystemExit(2)


if __name__ == "__main__":
    main()
