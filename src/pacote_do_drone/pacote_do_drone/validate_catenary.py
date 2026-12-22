"""Compare collected tether geometry and tension with contact-aware theory."""

import argparse
import csv
import json
import math
import re
import statistics
from pathlib import Path

from pacote_do_drone.catenary import (
    catenary_waypoints,
    theoretical_cable_point_from_drone,
    theoretical_drone_tension_n,
    theoretical_support_tension_n,
    theoretical_tension_components_n,
)


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def mean(values):
    return statistics.fmean(values) if values else math.nan


def rms(values):
    return math.sqrt(mean([value * value for value in values]))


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
            f"{path}: cable_points_json ausente ou inválido. "
            "Use uma coleta feita com o coletor atualizado."
        ) from error
    if len(points) < 4 or any(len(point) != 3 for point in points):
        raise ValueError(f"{path}: a amostra precisa conter os pontos 3D do cabo.")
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
            f"{path}: menos de duas amostras após estabilização de "
            f"{stabilization_s:.1f} s."
        )

    shape_world_errors = []
    shape_endpoint_aligned_errors = []
    root_position_errors = []
    support_position_errors = []
    measured_lengths = []
    measured_root_angles = []
    measured_support_angles = []
    anchor_forces = []
    tip_forces = []
    anchor_sensor_components = []
    tip_sensor_components = []
    anchor_sensor_frames = set()
    tip_sensor_frames = set()
    anchor_ages = []
    tip_ages = []
    support_drifts = []
    target_root = waypoint["drone_attachment_world"]
    target_support = waypoint["support_touchdown_world"]

    for row in rows:
        points = parse_points(row, path)
        cumulative = [0.0]
        for first, second in zip(points, points[1:]):
            cumulative.append(cumulative[-1] + distance(first, second))
        measured_lengths.append(cumulative[-1])
        measured_root = points[0]
        measured_support = points[-1]
        root_position_errors.append(distance(measured_root, target_root))
        support_position_errors.append(
            distance(measured_support, target_support)
        )
        root_correction = tuple(
            target - measured
            for target, measured in zip(target_root, measured_root)
        )
        support_correction = tuple(
            target - measured
            for target, measured in zip(target_support, measured_support)
        )

        for arc, measured_point in zip(cumulative, points):
            theoretical_point = theoretical_cable_point_from_drone(
                arc,
                waypoint,
            )
            shape_world_errors.append(
                distance(measured_point, theoretical_point)
            )
            fraction = arc / cumulative[-1] if cumulative[-1] > 0.0 else 0.0
            aligned_point = tuple(
                measured
                + (1.0 - fraction) * root_error
                + fraction * support_error
                for measured, root_error, support_error in zip(
                    measured_point,
                    root_correction,
                    support_correction,
                )
            )
            shape_endpoint_aligned_errors.append(
                distance(aligned_point, theoretical_point)
            )

        measured_root_angles.append(
            (float(row["alpha_d_rad"]), float(row["beta_d_rad"]))
        )
        measured_support_angles.append(
            (float(row["alpha_p_rad"]), float(row["beta_p_rad"]))
        )
        anchor_forces.append(float(row["anchor_force_norm"]))
        tip_forces.append(float(row["tip_force_norm"]))
        anchor_sensor_components.append(tuple(
            float(row[f"anchor_force_{axis}"]) for axis in "xyz"
        ))
        tip_sensor_components.append(tuple(
            float(row[f"tip_force_{axis}"]) for axis in "xyz"
        ))
        if row.get("anchor_force_frame_id"):
            anchor_sensor_frames.add(row["anchor_force_frame_id"])
        if row.get("tip_force_frame_id"):
            tip_sensor_frames.add(row["tip_force_frame_id"])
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

    expected_root_alpha = math.radians(waypoint["theoretical_drone_alpha_deg"])
    expected_root_beta = math.radians(waypoint["theoretical_drone_beta_deg"])
    expected_support_alpha = math.radians(waypoint["theoretical_support_alpha_deg"])
    expected_support_beta = math.radians(waypoint["theoretical_support_beta_deg"])
    root_alpha_error = [
        abs(wrap_angle(alpha - expected_root_alpha))
        for alpha, _ in measured_root_angles
    ]
    root_beta_error = [
        abs(wrap_angle(beta - expected_root_beta))
        for _, beta in measured_root_angles
    ]
    support_alpha_error = [
        abs(wrap_angle(alpha - expected_support_alpha))
        for alpha, _ in measured_support_angles
    ]
    support_beta_error = [
        abs(wrap_angle(beta - expected_support_beta))
        for _, beta in measured_support_angles
    ]
    expected_force = theoretical_drone_tension_n(waypoint)
    expected_support_force = theoretical_support_tension_n(waypoint)
    anchor_components = theoretical_tension_components_n(waypoint, "drone")
    support_components = theoretical_tension_components_n(waypoint, "support")
    measured_anchor_mean = mean(anchor_forces)
    measured_tip_mean = mean(tip_forces)
    anchor_errors = [force - expected_force for force in anchor_forces]
    tip_errors = [force - expected_support_force for force in tip_forces]

    return {
        "pose": waypoint["pose"],
        "drone_target_x_m": waypoint["drone_attachment_world"][0],
        "drone_target_y_m": waypoint["drone_attachment_world"][1],
        "drone_target_z_m": waypoint["drone_attachment_world"][2],
        "support_target_x_m": waypoint["support_connection_world"][0],
        "support_target_y_m": waypoint["support_connection_world"][1],
        "support_target_z_m": waypoint["support_connection_world"][2],
        "catenary_model": "two_endpoint_free_catenary",
        "theoretical_endpoint_slope_deg": (
            waypoint["theoretical_endpoint_slope_deg"]
        ),
        "theoretical_drone_elevation_deg": waypoint["theoretical_drone_elevation_deg"],
        "theoretical_support_elevation_deg": waypoint["theoretical_support_elevation_deg"],
        "azimuth_support_to_drone_deg": waypoint["azimuth_support_to_drone_deg"],
        "theoretical_drone_alpha_deg": waypoint["theoretical_drone_alpha_deg"],
        "theoretical_drone_beta_deg": waypoint["theoretical_drone_beta_deg"],
        "theoretical_support_alpha_deg": waypoint["theoretical_support_alpha_deg"],
        "theoretical_support_beta_deg": waypoint["theoretical_support_beta_deg"],
        "angle_reference_convention": waypoint["angle_reference_convention"],
        "target_height_consistency_error_m": (
            waypoint["target_height_consistency_error_m"]
        ),
        "target_position_consistency_error_m": (
            waypoint["target_position_consistency_error_m"]
        ),
        "support_position_consistency_error_m": (
            waypoint["support_position_consistency_error_m"]
        ),
        "arc_length_reconstructed_m": waypoint["arc_length_reconstructed_m"],
        "arc_length_error_m": waypoint["arc_length_error_m"],
        "num_links_theory": waypoint["num_links"],
        "link_length_theory_m": waypoint["link_length_m"],
        "cable_length_theory_m": waypoint["cable_length_m"],
        "radius_theory_m": waypoint["radius_m"],
        "linear_density_theory_kg_m": waypoint["linear_density_kg_m"],
        "gravity_theory_m_s2": waypoint["gravity_m_s2"],
        "samples": len(rows),
        "free_length_theory_m": waypoint["free_length_m"],
        "supported_length_theory_m": waypoint["supported_length_m"],
        "cable_length_measured_mean_m": mean(measured_lengths),
        "root_position_error_rms_m": rms(root_position_errors),
        "root_position_error_max_m": max(root_position_errors),
        "support_position_error_rms_m": rms(support_position_errors),
        "support_position_error_max_m": max(support_position_errors),
        "shape_rms_error_m": rms(shape_world_errors),
        "shape_max_error_m": max(shape_world_errors),
        "shape_rms_endpoint_aligned_m": rms(shape_endpoint_aligned_errors),
        "shape_max_endpoint_aligned_m": max(shape_endpoint_aligned_errors),
        "alpha_root_measured_circular_mean_deg": math.degrees(
            circular_mean([angle[0] for angle in measured_root_angles])
        ),
        "alpha_root_theory_deg": waypoint["theoretical_drone_alpha_deg"],
        "alpha_root_abs_error_mean_deg": math.degrees(mean(root_alpha_error)),
        "beta_root_measured_mean_deg": math.degrees(
            mean([angle[1] for angle in measured_root_angles])
        ),
        "beta_root_theory_deg": waypoint["theoretical_drone_beta_deg"],
        "beta_root_abs_error_mean_deg": math.degrees(mean(root_beta_error)),
        "alpha_support_measured_circular_mean_deg": math.degrees(
            circular_mean([angle[0] for angle in measured_support_angles])
        ),
        "alpha_support_theory_deg": waypoint["theoretical_support_alpha_deg"],
        "alpha_support_abs_error_mean_deg": math.degrees(mean(support_alpha_error)),
        "beta_support_measured_mean_deg": math.degrees(
            mean([angle[1] for angle in measured_support_angles])
        ),
        "beta_support_theory_deg": waypoint["theoretical_support_beta_deg"],
        "beta_support_abs_error_mean_deg": math.degrees(mean(support_beta_error)),
        "anchor_force_measured_mean_N": measured_anchor_mean,
        "anchor_force_theory_N": expected_force,
        "anchor_force_theory_horizontal_N": anchor_components["horizontal_magnitude_N"],
        "anchor_force_theory_x_world_N": anchor_components["force_world_x_N"],
        "anchor_force_theory_y_world_N": anchor_components["force_world_y_N"],
        "anchor_force_theory_z_world_N": anchor_components["force_world_z_N"],
        "anchor_sensor_force_x_mean_N": mean([v[0] for v in anchor_sensor_components]),
        "anchor_sensor_force_y_mean_N": mean([v[1] for v in anchor_sensor_components]),
        "anchor_sensor_force_z_mean_N": mean([v[2] for v in anchor_sensor_components]),
        "anchor_sensor_force_frame_id": ";".join(sorted(anchor_sensor_frames)),
        "tip_sensor_force_x_mean_N": mean([v[0] for v in tip_sensor_components]),
        "tip_sensor_force_y_mean_N": mean([v[1] for v in tip_sensor_components]),
        "tip_sensor_force_z_mean_N": mean([v[2] for v in tip_sensor_components]),
        "tip_sensor_force_frame_id": ";".join(sorted(tip_sensor_frames)),
        "anchor_force_bias_N": mean(anchor_errors),
        "anchor_force_std_N": statistics.pstdev(anchor_forces),
        "anchor_force_rmse_N": rms(anchor_errors),
        "anchor_force_error_pct": (
            100.0 * (measured_anchor_mean - expected_force) / expected_force
        ),
        "tip_force_measured_mean_N": measured_tip_mean,
        "tip_force_theory_N": expected_support_force,
        "tip_force_theory_horizontal_N": support_components["horizontal_magnitude_N"],
        "tip_force_theory_x_world_N": support_components["force_world_x_N"],
        "tip_force_theory_y_world_N": support_components["force_world_y_N"],
        "tip_force_theory_z_world_N": support_components["force_world_z_N"],
        "tip_force_bias_N": mean(tip_errors),
        "tip_force_std_N": statistics.pstdev(tip_forces),
        "tip_force_rmse_N": rms(tip_errors),
        "tip_force_error_pct": (
            100.0 * (measured_tip_mean - expected_support_force)
            / expected_support_force
        ),
        "anchor_time_offset_mean_ms": 1000.0 * mean(anchor_ages),
        "tip_time_offset_mean_ms": 1000.0 * mean(tip_ages),
        "support_drift_max_m": max(support_drifts),
    }


def mission_pose_files(directory):
    pattern = re.compile(r"^pose_(\d{2,})(?:_visit_\d{2,})?\.csv$")
    found = {}
    for path in sorted(directory.glob("pose_*.csv")):
        match = pattern.fullmatch(path.name)
        if match:
            pose = int(match.group(1))
            found.setdefault(pose, []).append(path)
    return [(pose, path) for pose in sorted(found) for path in found[pose]]


def validate_mission(
    directory,
    output,
    stabilization_s,
    parameters_path=None,
    scenario_id=None,
):
    if parameters_path is None:
        snapshot = directory / "parameters_used.json"
        if snapshot.is_file():
            parameters_path = snapshot
    manifest_path = directory / "mission_manifest.json"
    manifest = None
    if manifest_path.is_file():
        with manifest_path.open(encoding="utf-8") as source:
            manifest = json.load(source)
        waypoints = tuple(
            entry["waypoint"] for entry in manifest.get("poses", [])
        )
    else:
        waypoints = catenary_waypoints(parameters_path, scenario_id)
    files = mission_pose_files(directory)
    if not files:
        raise FileNotFoundError(f"Não encontrei pose_XX.csv em {directory}")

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
            f"{first_pose_path}: nenhuma amostra após estabilização de "
            f"{stabilization_s:.1f} s."
        )
    support_reference = tuple(
        float(baseline_row[f"support_pose_{axis}"]) for axis in "xyz"
    )

    rows = []
    for pose_number, path in files:
        if pose_number < 1 or pose_number > len(waypoints):
            raise ValueError(f"Pose fora do plano teórico: {path.name}")
        waypoint = waypoints[pose_number - 1]
        result = analyze_pose(
            path,
            waypoint,
            stabilization_s,
            support_reference,
        )
        result["scenario_id"] = waypoint["scenario_id"]
        result["scenario_name"] = waypoint["scenario_name"]
        if manifest:
            manifest_entry = manifest["poses"][pose_number - 1]
            result["pose_id"] = manifest_entry["pose_id"]
            result["measurement_role"] = manifest_entry.get(
                "measurement_role", "sample"
            )
            result["mission_id"] = manifest["mission_id"]
            result["validation_mode"] = manifest["mode"]
            result["pose_slack_m"] = waypoint.get("cable_slack_m", math.nan)
            result["pose_horizontal_distance_m"] = waypoint.get(
                "horizontal_span_m", math.nan
            )
            result["pose_height_difference_m"] = waypoint.get(
                "vertical_rise_m", math.nan
            )
            result["order_seed"] = manifest.get("order_seed")
            result["generation_seed"] = manifest.get("generation_seed")
        else:
            result["pose_id"] = f"{waypoint['scenario_id']}_{pose_number:03d}"
            result["measurement_role"] = "sample"
            result["mission_id"] = directory.name
            result["validation_mode"] = waypoint["scenario_id"]
            result["pose_slack_m"] = waypoint.get("cable_slack_m", math.nan)
            result["pose_horizontal_distance_m"] = waypoint.get(
                "horizontal_span_m", math.nan
            )
            result["pose_height_difference_m"] = waypoint.get(
                "vertical_rise_m", math.nan
            )
            result["order_seed"] = ""
            result["generation_seed"] = ""
        criteria = waypoint["acceptance_criteria"]
        failed_criteria = []
        for criterion, limit in criteria.items():
            metric = criterion.removeprefix("max_")
            use_absolute_value = metric.endswith("_abs")
            if use_absolute_value:
                metric = metric.removesuffix("_abs")
            measured = float(result[metric])
            if use_absolute_value:
                measured = abs(measured)
            if measured > float(limit):
                failed_criteria.append(criterion)
        result["criteria_pass"] = not failed_criteria
        result["criteria_failed"] = json.dumps(failed_criteria)
        result["source_file"] = path.name
        rows.append(result)

    fields = list(rows[0].keys())
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as target:
        writer = csv.DictWriter(target, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    print("=== Comparação com catenária entre os dois pontos de conexão ===")
    print(
        "Pose | pos. raiz | pos. ponta | forma RMS alinhada | erro beta | "
        "viés tensão drone | viés tensão ponta"
    )
    for row in rows:
        print(
            f"{row['pose']:02d} | "
            f"{row['root_position_error_rms_m']:.4f} m | "
            f"{row['support_position_error_rms_m']:.4f} m | "
            f"{row['shape_rms_endpoint_aligned_m']:.4f} m | "
            f"{row['beta_root_abs_error_mean_deg']:.2f}° | "
            f"{row['anchor_force_bias_N']:+.4f} N | "
            f"{row['tip_force_bias_N']:+.4f} N"
        )
    print(f"Resultado detalhado: {output}")
    print(f"Poses teóricas calculadas: {len(waypoints)}.")
    if waypoints[0]["acceptance_criteria"]:
        passed = sum(row["criteria_pass"] for row in rows)
        print(
            f"Critérios preliminares: {passed}/{len(rows)} poses aprovadas. "
            "Consulte criteria_failed no relatório para os critérios reprovados."
        )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Compara as posições dos elos e a tensão do lado do drone com "
            "catenárias teóricas ligadas a um poste fixo."
        )
    )
    parser.add_argument("mission_dir", type=Path)
    parser.add_argument(
        "--estabilizacao", type=float, default=5.0,
        help="Segundos iniciais descartados em cada pose (padrão: 5).",
    )
    parser.add_argument("-o", "--output", type=Path, default=None)
    parser.add_argument(
        "--parameters",
        type=Path,
        default=None,
        help="JSON de parâmetros correspondente à missão (padrão: configuração atual do pacote).",
    )
    parser.add_argument(
        "--scenario",
        default=None,
        help="ID do cenário no JSON (padrão: cenário ativo no snapshot da missão).",
    )
    args = parser.parse_args()
    if args.estabilizacao < 0.0:
        parser.error("A estabilização não pode ser negativa.")
    output = args.output or args.mission_dir / "catenary_validation.csv"
    validate_mission(
        args.mission_dir,
        output,
        args.estabilizacao,
        args.parameters,
        args.scenario,
    )


if __name__ == "__main__":
    main()
