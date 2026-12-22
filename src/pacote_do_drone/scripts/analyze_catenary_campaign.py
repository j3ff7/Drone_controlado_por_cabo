#!/usr/bin/env python3
"""Aggregate pose-level catenary validation reports across missions."""

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


PROJECT_ROOT = Path(__file__).resolve().parents[3]
PACKAGE_ROOT = PROJECT_ROOT / "src" / "pacote_do_drone"
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from pacote_do_drone.validate_catenary import validate_mission


ERROR_METRICS = {
    "root_position_error_rms_m": ("Erro RMS de posição da raiz", False),
    "shape_rms_endpoint_aligned_m": ("Erro RMS de forma alinhada", False),
    "alpha_root_abs_error_mean_deg": ("Erro absoluto de alfa na raiz", False),
    "beta_root_abs_error_mean_deg": ("Erro absoluto de beta na raiz", False),
    "anchor_force_error_pct": ("Erro percentual de tensão na raiz", True),
}
GEOMETRY_FEATURES = {
    "pose_slack_m": "Folga (m)",
    "pose_horizontal_distance_m": "Distância horizontal (m)",
    "pose_height_difference_m": "Diferença de altura (m)",
    "theoretical_endpoint_slope_deg": "Inclinação teórica na raiz (graus)",
    "anchor_force_theory_N": "Tensão teórica na raiz (N)",
}


def _bool(value):
    return str(value).strip().lower() in {"1", "true", "yes"}


def _write_csv(path, rows, fields):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as target:
        writer = csv.DictWriter(target, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _statistics_row(metric, values, group_type, group_id):
    if not values:
        return None
    return {
        "group_type": group_type,
        "group_id": group_id,
        "metric": metric,
        "n_mission_pose_results": len(values),
        "mean": statistics.fmean(values),
        "standard_deviation": statistics.pstdev(values),
        "maximum_absolute_error": max(abs(value) for value in values),
        "rmse": math.sqrt(statistics.fmean(value * value for value in values)),
    }


def analyze_campaign(root, mission_names=None, output_dir=None, stabilization_s=5.0):
    root = Path(root).expanduser()
    if mission_names:
        missions = [root / name for name in mission_names]
    else:
        missions = sorted(
            path for path in root.glob("mission_*")
            if path.is_dir() and any(path.glob("pose_*.csv"))
        )
    missions = [path for path in missions if path.is_dir()]
    if not missions:
        raise FileNotFoundError(f"Não encontrei missões com poses em {root}.")

    output_dir = Path(output_dir) if output_dir else root / "campaign_analysis"
    output_dir.mkdir(parents=True, exist_ok=True)
    observations = []
    mission_summaries = []
    skipped_missions = []
    for mission in missions:
        report = mission / "catenary_validation.csv"
        report_needs_refresh = not report.is_file()
        if report.is_file():
            with report.open(newline="", encoding="utf-8") as source:
                headers = next(csv.reader(source), [])
            report_needs_refresh = "criteria_pass" not in headers
        if report_needs_refresh:
            try:
                validate_mission(
                    mission,
                    report,
                    stabilization_s,
                )
            except Exception as error:
                skipped_missions.append(
                    {"mission_id": mission.name, "reason": str(error)}
                )
                continue
        with report.open(newline="", encoding="utf-8") as source:
            rows = list(csv.DictReader(source))
        if not rows:
            continue
        passed = sum(_bool(row.get("criteria_pass", "false")) for row in rows)
        manifest_path = mission / "mission_manifest.json"
        expected_poses = len(rows)
        if manifest_path.is_file():
            with manifest_path.open(encoding="utf-8") as source:
                expected_poses = len(json.load(source).get("poses", []))
        mission_complete = len(rows) == expected_poses
        sample_rows = [
            row for row in rows if row.get("measurement_role", "sample") == "sample"
        ]
        mission_summaries.append(
            {
                "mission_id": mission.name,
                "pose_results": len(rows),
                "sample_pose_results": len(sample_rows),
                "drift_control_results": len(rows) - len(sample_rows),
                "expected_pose_results": expected_poses,
                "mission_complete": mission_complete,
                "poses_passed": passed,
                "pose_pass_rate_pct": 100.0 * passed / len(rows),
                "mission_passed": mission_complete and passed == len(rows),
                "scenario_id": rows[0].get("scenario_id", ""),
                "validation_mode": rows[0].get("validation_mode", ""),
            }
        )
        for row in rows:
            row["mission_id"] = row.get("mission_id") or mission.name
            row["pose_id"] = row.get("pose_id") or (
                f"{row.get('scenario_id', 'unknown')}_{int(float(row['pose'])):03d}"
            )
            observations.append(row)

    if not observations:
        raise ValueError("Os relatórios das missões não contêm poses analisáveis.")
    _write_csv(
        output_dir / "mission_summary.csv",
        mission_summaries,
        list(mission_summaries[0].keys()),
    )
    if skipped_missions:
        _write_csv(
            output_dir / "skipped_missions.csv",
            skipped_missions,
            list(skipped_missions[0].keys()),
        )

    statistics_rows = []
    group_ids = sorted({row["pose_id"] for row in observations})
    for metric, (_, absolute_error) in ERROR_METRICS.items():
        overall = []
        for row in observations:
            try:
                value = float(row[metric])
            except (TypeError, ValueError, KeyError):
                continue
            overall.append(abs(value) if absolute_error else value)
        summary = _statistics_row(metric, overall, "all_poses", "all")
        if summary:
            statistics_rows.append(summary)
        for pose_id in group_ids:
            values = []
            for row in observations:
                if row["pose_id"] != pose_id:
                    continue
                try:
                    value = float(row[metric])
                except (TypeError, ValueError, KeyError):
                    continue
                values.append(abs(value) if absolute_error else value)
            summary = _statistics_row(metric, values, "pose_id", pose_id)
            if summary:
                statistics_rows.append(summary)
    _write_csv(
        output_dir / "campaign_statistics.csv",
        statistics_rows,
        list(statistics_rows[0].keys()),
    )

    metrics_to_plot = (
        "root_position_error_rms_m",
        "shape_rms_endpoint_aligned_m",
        "beta_root_abs_error_mean_deg",
        "anchor_force_error_pct",
    )
    geometric_observations = [
        row for row in observations
        if row.get("measurement_role", "sample") == "sample"
    ]
    for metric in metrics_to_plot:
        _, absolute_error = ERROR_METRICS[metric]
        fig, axes = plt.subplots(1, len(GEOMETRY_FEATURES), figsize=(18, 4))
        for ax, (feature, label) in zip(axes, GEOMETRY_FEATURES.items()):
            xs, ys = [], []
            for row in geometric_observations:
                try:
                    x_value = float(row[feature])
                    y_value = float(row[metric])
                except (TypeError, ValueError, KeyError):
                    continue
                xs.append(x_value)
                ys.append(abs(y_value) if absolute_error else y_value)
            ax.scatter(xs, ys, s=18, alpha=0.7)
            ax.set_xlabel(label)
            ax.set_ylabel(ERROR_METRICS[metric][0])
            ax.grid(True, alpha=0.25)
        fig.suptitle(f"{ERROR_METRICS[metric][0]} versus geometria — campanha")
        fig.tight_layout()
        fig.savefig(output_dir / f"{metric}_versus_geometry.png", dpi=160)
        plt.close(fig)

    total_poses = sum(item["pose_results"] for item in mission_summaries)
    passed_poses = sum(item["poses_passed"] for item in mission_summaries)
    passed_missions = sum(item["mission_passed"] for item in mission_summaries)
    print(f"Missões analisadas: {len(mission_summaries)}")
    if skipped_missions:
        print(f"Missões sem análise: {len(skipped_missions)} (consulte skipped_missions.csv)")
    print(
        f"Poses aprovadas: {passed_poses}/{total_poses} "
        f"({100.0 * passed_poses / total_poses:.1f}%)"
    )
    print(
        f"Missões aprovadas: {passed_missions}/{len(mission_summaries)} "
        f"({100.0 * passed_missions / len(mission_summaries):.1f}%)"
    )
    print(f"Resumo da campanha salvo em {output_dir}")
    return output_dir


def main():
    parser = argparse.ArgumentParser(
        description="Consolida métricas de várias missões de catenária."
    )
    parser.add_argument("--root", type=Path, default=PROJECT_ROOT / "results/validation")
    parser.add_argument("--missions", nargs="*", default=None)
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--stabilization", type=float, default=5.0)
    args = parser.parse_args()
    analyze_campaign(
        args.root,
        args.missions,
        args.output_dir,
        args.stabilization,
    )


if __name__ == "__main__":
    main()
