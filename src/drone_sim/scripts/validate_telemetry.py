#!/usr/bin/env python3
"""
Compare fixed-post and hovering-drone simulation telemetry.

Exemplo:
python3 validate_telemetry.py

To compare one pair:
python3 validate_telemetry.py \
    --post telemetry_001.csv \
    --drone pose_01.csv \
    --drone-stabilization 5 \
    --output validation_results

O script:
- discards a configurable initial interval from each recording;
- compares force magnitudes at the root and tip;
- computes means, standard deviations, extrema, and coefficients of variation;
- analyzes drone position variation;
- writes metrics CSVs and PNG plots.

Note:
The two collectors use different angle frames and definitions.
Angle statistics are therefore presented separately.
The script does not subtract angles between configurations.
"""

import argparse
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


PROJECT_ROOT = Path(__file__).resolve().parents[3]
POST_POSES = {
    "pose_01": "pose_01_x0_y0",
    "pose_02": "pose_02_xm0_2_y0",
    "pose_03": "pose_03_xm0_4_y0",
    "pose_04": "pose_04_xm0_6_y0",
    "pose_05": "pose_05_xm0_2_y0_5",
    "pose_06": "pose_06_xm0_2_ym0_5",
}


def load_csv(path, name):
    path = Path(path).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f"{name} file not found: {path}")

    # The input CSVs use commas as delimiters and decimal points.
    df = pd.read_csv(path)
    if df.empty:
        raise ValueError(f"The {name} file is empty: {path}")

    return df


def select_column(df, alternatives, description, required=True):
    for column in alternatives:
        if column in df.columns:
            return column
    if required:
        raise ValueError(
            f"Could not find the {description} column. "
            f"Accepted names: {alternatives}\n"
            f"Available columns: {list(df.columns)}"
        )
    return None


def prepare_data(df, kind, stabilization_seconds):
    """Normalize column names for time, force, position, and angles."""
    if kind == "post":
        time_column = select_column(
            df, ["sim_time_s", "time_s"], "post time"
        )
        anchor = select_column(
            df, ["anchor_force_norm_N", "anchor_force_norm"],
            "root force magnitude"
        )
        tip = select_column(
            df, ["tip_force_norm_N", "tip_force_norm"],
            "tip force magnitude"
        )
        angles = {
            "root_roll_rad": "root_segment1_roll_rad",
            "root_pitch_rad": "root_segment1_pitch_rad",
            "root_yaw_rad": "root_segment1_yaw_rad",
            "tip_joint_axis1_rad": "last_segment_tip_axis1_rad",
            "tip_joint_axis2_rad": "last_segment_tip_axis2_rad",
        }
        positions = {}
    else:
        time_column = select_column(df, ["time_s", "sim_time_s"], "drone time")
        anchor = select_column(
            df, ["anchor_force_norm", "anchor_force_norm_N"],
            "root force magnitude"
        )
        tip = select_column(
            df, ["tip_force_norm", "tip_force_norm_N"],
            "tip force magnitude"
        )
        angles = {
            "alpha_drone_rad": "alpha_d_rad",
            "beta_drone_rad": "beta_d_rad",
            "root_roll_rad": "root_segment1_roll_rad",
            "root_pitch_rad": "root_segment1_pitch_rad",
            "root_yaw_rad": "root_segment1_yaw_rad",
            "alpha_tip_rad": "alpha_p_rad",
            "beta_tip_rad": "beta_p_rad",
        }
        positions = {
            "drone_x_m": "drone_pose_x",
            "drone_y_m": "drone_pose_y",
            "drone_z_m": "drone_pose_z",
        }

    result = pd.DataFrame()
    result["time_s"] = pd.to_numeric(df[time_column], errors="coerce")
    result["root_force_N"] = pd.to_numeric(df[anchor], errors="coerce")
    result["tip_force_N"] = pd.to_numeric(df[tip], errors="coerce")

    for name, column in angles.items():
        if column in df.columns:
            result[name] = pd.to_numeric(df[column], errors="coerce")

    for name, column in positions.items():
        if column in df.columns:
            result[name] = pd.to_numeric(df[column], errors="coerce")

    result = result.replace([np.inf, -np.inf], np.nan)
    result = result.dropna(subset=[
        "time_s", "root_force_N", "tip_force_N"
    ])
    result = result.sort_values("time_s").reset_index(drop=True)

    if result.empty:
        raise ValueError(f"No valid samples in the {kind} file.")

    # Time may start at any absolute value. Trim relative to
    # the first recorded sample in each file.
    result["relative_time_s"] = (
        result["time_s"] - result["time_s"].iloc[0]
    )
    result = result[
        result["relative_time_s"] >= stabilization_seconds
    ].copy()

    if len(result) < 2:
        raise ValueError(
            f"After discarding {stabilization_seconds:.1f} s for stabilization, "
            f"fewer than two samples remain in the {kind} file. "
            "Reduce the stabilization period or record a longer run."
        )

    result["relative_time_s"] -= stabilization_seconds
    return result.reset_index(drop=True)


def series_statistics(series):
    series = pd.to_numeric(series, errors="coerce").dropna()
    if series.empty:
        return {
            "samples": 0, "mean": np.nan, "standard_deviation": np.nan,
            "minimum": np.nan, "maximum": np.nan, "cv_percent": np.nan,
        }

    mean = series.mean()
    desvio = series.std(ddof=1) if len(series) > 1 else 0.0
    cv = abs(desvio / mean) * 100 if abs(mean) > 1e-12 else np.nan

    return {
        "samples": int(len(series)),
        "mean": float(mean),
        "standard_deviation": float(desvio),
        "minimum": float(series.min()),
        "maximum": float(series.max()),
        "cv_percent": float(cv) if np.isfinite(cv) else np.nan,
    }


def build_metrics(data, name):
    linhas = []
    colunas = [
        ("root_force_N", "Root tension (N)"),
        ("tip_force_N", "Tip tension (N)"),
    ]

    for column, description in colunas:
        stats = series_statistics(data[column])
        linhas.append({"configuration": name, "quantity": description, **stats})

    for column in data.columns:
        if column.endswith("_m") or column.endswith("_rad"):
            stats = series_statistics(data[column])
            linhas.append({
                "configuration": name,
                "quantity": column,
                **stats,
            })

    return linhas


def print_comparison(metrics, post, drone):
    tabela = pd.DataFrame(metrics)
    print("\n=== METRICS AFTER STABILIZATION ===")
    print(
        tabela.to_string(
            index=False,
            formatters={
                "mean": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "standard_deviation": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "minimum": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "maximum": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "cv_percent": lambda x: f"{x:.2f}%" if pd.notna(x) else "-",
            },
        )
    )

    print("\n=== MEAN TENSION DIFFERENCE: DRONE VS. POST ===")
    for column, name in [
        ("root_force_N", "Root"),
        ("tip_force_N", "Tip"),
    ]:
        post_mean = series_statistics(post[column])["mean"]
        drone_mean = series_statistics(drone[column])["mean"]
        if abs(post_mean) > 1e-12:
            difference = (drone_mean - post_mean) / abs(post_mean) * 100
            print(
                f"{name}: post={post_mean:.6f} N | "
                f"drone={drone_mean:.6f} N | difference={difference:+.2f}%"
            )


def plot_comparison(post, drone, output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)

    # Tension plots
    fig, axes = plt.subplots(2, 1, figsize=(11, 8), sharex=False)
    for axis, column, titulo in [
        (axes[0], "root_force_N", "Root tension"),
        (axes[1], "tip_force_N", "Tip tension"),
    ]:
        axis.plot(
            post["relative_time_s"], post[column],
            label="Post", linewidth=1.2
        )
        axis.plot(
            drone["relative_time_s"], drone[column],
            label="Drone", linewidth=1.2
        )
        axis.set_title(titulo)
        axis.set_ylabel("Force (N)")
        axis.set_xlabel("Time after stabilization (s)")
        axis.grid(True, alpha=0.3)
        axis.legend()
    fig.tight_layout()
    fig.savefig(output_dir / "tension_comparison.png", dpi=160)
    plt.close(fig)

    # Plot drone position when available
    pos_cols = ["drone_x_m", "drone_y_m", "drone_z_m"]
    presentes = [c for c in pos_cols if c in drone.columns]
    if presentes:
        fig, axes = plt.subplots(
            len(presentes), 1, figsize=(10, 3 * len(presentes)), sharex=True
        )
        if len(presentes) == 1:
            axes = [axes]
        for axis, column in zip(axes, presentes):
            axis.plot(
                drone["relative_time_s"], drone[column],
                label=column, linewidth=1.2
            )
            axis.set_ylabel("Position (m)")
            axis.set_title(column)
            axis.grid(True, alpha=0.3)
        axes[-1].set_xlabel("Time after stabilization (s)")
        fig.tight_layout()
        fig.savefig(output_dir / "drone_position.png", dpi=160)
        plt.close(fig)

    # Plot angles separately for each configuration:
    # the angle frames are not assumed to match.
    for name, data in [("post", post), ("drone", drone)]:
        colunas = [c for c in data.columns if c.endswith("_rad")]
        if not colunas:
            continue
        fig, axes = plt.subplots(
            len(colunas), 1,
            figsize=(10, 2.8 * len(colunas)),
            sharex=True
        )
        if len(colunas) == 1:
            axes = [axes]
        for axis, column in zip(axes, colunas):
            axis.plot(
                data["relative_time_s"], data[column],
                linewidth=1.1
            )
            axis.set_ylabel("rad")
            axis.set_title(column)
            axis.grid(True, alpha=0.3)
        axes[-1].set_xlabel("Time after stabilization (s)")
        fig.tight_layout()
        fig.savefig(output_dir / f"{name}_angles.png", dpi=160)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Compare drone telemetry with post data for the mission_002 poses. "
            "Without --post/--drone, process the six poses automatically."
        )
    )
    parser.add_argument("--post", help="Post simulation CSV (single comparison)")
    parser.add_argument("--drone", help="Drone simulation CSV (single comparison)")
    parser.add_argument(
        "--mission-dir", type=Path,
        default=PROJECT_ROOT / "results/validation/mission_002",
        help="Directory containing pose_XX.csv (default: results/validation/mission_002).",
    )
    parser.add_argument(
        "--post-dir", type=Path,
        default=PROJECT_ROOT / "results/post_validation/poses_10s",
        help="Directory containing post telemetry subdirectories.",
    )
    parser.add_argument(
        "--post-stabilization", type=float, default=0.0,
        help="Initial seconds discarded from the post CSV (default: 0)."
    )
    parser.add_argument(
        "--drone-stabilization", type=float, default=5.0,
        help="Initial seconds discarded from the drone CSV (default: 5)."
    )
    parser.add_argument(
        "--output", type=Path, default=None,
        help=(
            "Output directory. Automatic mode uses "
            "mission-dir/post_comparison; for a single pair, "
            "uses validation_results."
        )
    )
    args = parser.parse_args()

    if bool(args.post) != bool(args.drone):
        parser.error("Provide --post and --drone together to compare one pair.")
    if args.post_stabilization < 0 or args.drone_stabilization < 0:
        parser.error("Stabilization times cannot be negative.")

    if args.post:
        pairs = [(Path(args.post).expanduser(), Path(args.drone).expanduser())]
        base_output_dir = args.output or Path("validation_results")
        output_dirs = [base_output_dir.expanduser()]
    else:
        mission_dir = args.mission_dir.expanduser()
        post_data_dir = args.post_dir.expanduser()
        pairs = []
        output_dirs = []
        for pose, post_case_dir in POST_POSES.items():
            pairs.append((
                post_data_dir / post_case_dir / "telemetry_001.csv",
                mission_dir / f"{pose}.csv",
            ))
            output_dirs.append(args.output.expanduser() / pose if args.output else
                          mission_dir / "post_comparison" / pose)

    for (post_file, drone_file), output_dir in zip(pairs, output_dirs):
        print(f"\n### Comparison {drone_file.stem} ###")
        raw_post = load_csv(post_file, "post")
        raw_drone = load_csv(drone_file, "drone")

        post = prepare_data(
            raw_post, "post", args.post_stabilization
        )
        drone = prepare_data(
            raw_drone, "drone", args.drone_stabilization
        )

        output_dir.mkdir(parents=True, exist_ok=True)
        metrics = (
            build_metrics(post, "Post")
            + build_metrics(drone, "Drone")
        )
        table = pd.DataFrame(metrics)
        table.to_csv(output_dir / "comparison_metrics.csv", index=False)

        # Save the sample windows used for analysis.
        post.to_csv(output_dir / "stabilized_post.csv", index=False)
        drone.to_csv(output_dir / "stabilized_drone.csv", index=False)

        print_comparison(metrics, post, drone)
        plot_comparison(post, drone, output_dir)

        print("\n=== ANALYZED DURATION ===")
        print(
            f"Post: {post['relative_time_s'].iloc[-1]:.2f} s "
            f"({len(post)} samples)"
        )
        print(
            f"Drone: {drone['relative_time_s'].iloc[-1]:.2f} s "
            f"({len(drone)} samples)"
        )
        print(f"\nResults saved to: {output_dir.resolve()}")
        print("Files: comparison_metrics.csv, tension_comparison.png,")
        print("          drone_position.png when position data are available,")
        print("          post_angles.png, drone_angles.png and filtered CSVs.")


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"\nERROR: {error}", file=sys.stderr)
        sys.exit(1)
