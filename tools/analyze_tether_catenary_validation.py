#!/usr/bin/env python3
"""Run MATLAB post-processing and verify the frozen Gazebo baseline."""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
from pathlib import Path


REPO = Path(__file__).resolve().parents[1]
MATLAB_DIR = REPO / "MATLAB" / "gazebo_validation"


def sha256(path: Path) -> str:
    digest = hashlib.sha256(path.read_bytes())
    return digest.hexdigest()


def matlab_quote(path: Path) -> str:
    return str(path.resolve()).replace("'", "''")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--skip-matlab", action="store_true")
    args = parser.parse_args()
    run_dir = args.run_dir.resolve()

    configuration_path = run_dir / "configuration.json"
    if not configuration_path.is_file():
        raise SystemExit(f"Missing {configuration_path}")
    configuration = json.loads(configuration_path.read_text(encoding="utf-8"))

    changed = []
    for relative, expected in configuration["gazebo_effective_baseline_sha256"].items():
        path = REPO / relative
        actual = sha256(path)
        if actual != expected:
            changed.append({"path": relative, "before": expected, "after": actual})
    configuration["gazebo_regression"] = {
        "model_changed_during_validation": bool(changed),
        "hash_mismatches": changed,
    }
    configuration_path.write_text(
        json.dumps(configuration, indent=2) + "\n", encoding="utf-8"
    )
    if changed:
        raise SystemExit(f"Gazebo baseline changed during validation: {changed}")

    if not args.skip_matlab:
        expression = (
            f"addpath('{matlab_quote(MATLAB_DIR)}'); "
            f"run_catenary_validation('{matlab_quote(run_dir)}');"
        )
        log_path = run_dir / "matlab.log"
        result = subprocess.run(
            ["matlab", "-batch", expression],
            cwd=REPO,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        log_path.write_text(result.stdout, encoding="utf-8")
        if result.returncode:
            raise SystemExit(
                f"MATLAB failed ({result.returncode}). See {log_path}\n{result.stdout}"
            )

    required = (
        "configuration.json", "gazebo_chain.csv", "matlab_chain.csv",
        "angles.json", "metrics.json", "comparison_3d.png",
        "angle_comparison.png",
    )
    missing = [name for name in required if not (run_dir / name).is_file()]
    if missing:
        raise SystemExit(f"Validation outputs missing: {missing}")

    metrics = json.loads((run_dir / "metrics.json").read_text(encoding="utf-8"))
    angles = json.loads((run_dir / "angles.json").read_text(encoding="utf-8"))
    print(f"shape RMS = {metrics['shape_rms_m']:.6f} m")
    print(f"shape max = {metrics['shape_max_m']:.6f} m")
    print(f"anchor tangent error = {metrics['anchor_tangent_error_deg']:.3f} deg")
    print(f"drone tangent error = {metrics['drone_tangent_error_deg']:.3f} deg")
    print(
        "anchor az/el Gazebo = "
        f"{angles['anchor_gazebo']['azimuth_deg']:.2f}/"
        f"{angles['anchor_gazebo']['elevation_deg']:.2f} deg"
    )
    print(
        "drone az/el Gazebo = "
        f"{angles['drone_gazebo']['azimuth_deg']:.2f}/"
        f"{angles['drone_gazebo']['elevation_deg']:.2f} deg"
    )
    print(f"Gazebo baseline changed = NO")
    print(f"Results = {run_dir}")


if __name__ == "__main__":
    main()

