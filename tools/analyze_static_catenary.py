#!/usr/bin/env python3
"""Run the MATLAB comparison for the isolated static fixture."""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from pathlib import Path


REPO = Path(__file__).resolve().parents[1]
MATLAB_DIR = REPO / "MATLAB" / "gazebo_validation"


def quote(path: Path) -> str:
    return str(path.resolve()).replace("'", "''")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", type=Path, required=True)
    args = parser.parse_args()
    run_dir = args.run_dir.resolve()
    configuration_path = run_dir / "configuration.json"
    configuration = json.loads(configuration_path.read_text(encoding="utf-8"))

    mismatches = []
    for relative, expected in configuration["gazebo_baseline"]["tether_sha256"].items():
        actual = hashlib.sha256((REPO / relative).read_bytes()).hexdigest()
        if actual != expected:
            mismatches.append(relative)
    if mismatches:
        raise SystemExit(f"Frozen tether baseline changed: {mismatches}")

    expression = (
        f"addpath('{quote(MATLAB_DIR)}'); "
        f"run_static_catenary_validation('{quote(run_dir)}');"
    )
    result = subprocess.run(
        ["matlab", "-batch", expression], cwd=REPO, text=True,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    )
    (run_dir / "matlab.log").write_text(result.stdout, encoding="utf-8")
    if result.returncode:
        raise SystemExit(f"MATLAB failed. See {run_dir / 'matlab.log'}\n{result.stdout}")

    required = (
        "configuration.json", "gazebo_chain.csv", "matlab_chain.csv",
        "gazebo_angles.json", "matlab_angles.json", "metrics.json",
        "catenary_comparison_3d.png",
    )
    missing = [name for name in required if not (run_dir / name).is_file()]
    if missing:
        raise SystemExit(f"Missing outputs: {missing}")

    metrics = json.loads((run_dir / "metrics.json").read_text(encoding="utf-8"))
    print(f"shape RMS = {metrics['shape_rms_m']:.6f} m")
    print(f"shape max = {metrics['shape_max_m']:.6f} m")
    print(f"anchor tangent error = {metrics['anchor_tangent_error_deg']:.3f} deg")
    print(f"upper tangent error = {metrics['upper_tangent_error_deg']:.3f} deg")
    print(f"MATLAB/Gazebo length mismatch = {metrics['length_mismatch_m']:.6f} m")
    print(f"upper target error = {metrics['upper_target_error_m']:.6f} m")
    print(f"results = {run_dir}")


if __name__ == "__main__":
    main()

