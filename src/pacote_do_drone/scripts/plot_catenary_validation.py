#!/usr/bin/env python3
"""Generate position, shape, angle, and tension plots for a catenary mission."""

import argparse
import csv
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages


PROJECT_ROOT = Path(__file__).resolve().parents[3]
VALIDATION_ROOT = PROJECT_ROOT / "results" / "validation"
PACKAGE_ROOT = PROJECT_ROOT / "src" / "pacote_do_drone"
PARAMETERS_FILE = PACKAGE_ROOT / "tether_package" / "parameters" / "tether_parameters_catenary.json"
MISSION_PATTERN = re.compile(r"^mission_(\d+)$")
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from pacote_do_drone.catenary import (
    solve_catenary_between_endpoints,
    theoretical_cable_point_from_drone,
)


def read_report(path):
    with path.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    if not rows:
        raise ValueError(f"O relatório não contém poses: {path}")
    return rows


def numbers(rows, field):
    """Read a numeric CSV column, preserving missing values as NaN."""
    result = []
    for row in rows:
        value = row.get(field, "")
        try:
            result.append(float(value))
        except (TypeError, ValueError):
            result.append(math.nan)
    return result


def mission_directories():
    found = []
    if not VALIDATION_ROOT.is_dir():
        return found
    for path in VALIDATION_ROOT.iterdir():
        match = MISSION_PATTERN.fullmatch(path.name)
        report = path / "catenary_validation.csv"
        has_pose_data = any(path.glob("pose_*.csv"))
        if path.is_dir() and match and (report.is_file() or has_pose_data):
            found.append((int(match.group(1)), path))
    return sorted(found)


def choose_mission(value):
    if value:
        candidate = Path(value).expanduser()
        if candidate.is_file() and candidate.name == "catenary_validation.csv":
            return candidate.parent
        if candidate.is_dir():
            return candidate
        name = value if value.startswith("mission_") else f"mission_{int(value):03d}"
        path = VALIDATION_ROOT / name
        if path.is_dir():
            return path
        raise FileNotFoundError(f"Pasta da missão não encontrada: {path}")

    available = mission_directories()
    if not available:
        raise FileNotFoundError(
            f"Não encontrei catenary_validation.csv em {VALIDATION_ROOT}"
        )
    if sys.stdin.isatty() and len(available) > 1:
        print("Missões com relatório de catenária:")
        for index, (_, path) in enumerate(available, start=1):
            print(f"  {index}. {path.name}")
        while True:
            selection = input("Escolha o número da missão: ").strip()
            try:
                return available[int(selection) - 1][1]
            except (ValueError, IndexError):
                print("Opção inválida; escolha um número da lista.")
    return available[-1][1]


def mission_pose_numbers(rows):
    return [int(float(row["pose"])) for row in rows]


def mission_pose_labels(rows):
    """Label each pose with its commanded world target when available."""
    labels = []
    for row in rows:
        pose = int(float(row["pose"]))
        coordinates = [row.get(f"drone_target_{axis}_m", "") for axis in "xyz"]
        try:
            x, y, z = (float(value) for value in coordinates)
        except (TypeError, ValueError):
            labels.append(f"Pose {pose}")
        else:
            labels.append(f"P{pose}\n({x:.2f}, {y:.2f}, {z:.2f}) m")
    return labels


def style_axes(ax, title, ylabel, xlabel="Pose"):
    ax.set_title(title)
    ax.set_ylabel(ylabel)
    ax.set_xlabel(xlabel)
    ax.grid(True, alpha=0.3)


def finish_figure(fig, output_dir, stem):
    fig.tight_layout()
    fig.savefig(output_dir / f"{stem}.png", dpi=180, bbox_inches="tight")
    fig.savefig(output_dir / f"{stem}.pdf", bbox_inches="tight")


def plot_position_errors(rows, poses, output_dir):
    labels = mission_pose_labels(rows)
    root = numbers(rows, "root_position_error_rms_m")
    support = numbers(rows, "support_position_error_rms_m")
    drift = numbers(rows, "support_drift_max_m")
    if all(math.isnan(value) for value in root + support + drift):
        drift = numbers(rows, "rover_drift_max_m")
    if all(math.isnan(value) for value in root + support + drift):
        return None

    fig, (ax_position, ax_drift) = plt.subplots(1, 2, figsize=(11, 4.5))
    width = 0.36
    ax_position.bar(
        [pose - width / 2 for pose in poses],
        [value * 100 for value in root],
        width,
        label="Raiz do cabo vs. alvo",
    )
    ax_position.bar(
        [pose + width / 2 for pose in poses],
        [value * 100 for value in support],
        width,
        label="Ponta vs. referência do apoio",
    )
    ax_position.set_xticks(poses, labels)
    ax_position.tick_params(axis="x", labelrotation=12, labelsize=8)
    ax_position.legend()
    style_axes(
        ax_position,
        "Erro de posicionamento",
        "Erro RMS (cm)",
        xlabel="Pose e alvo da conexão no drone [x, y, z] (m)",
    )

    ax_drift.bar(poses, [value * 1000 for value in drift], color="#7c5cbf")
    ax_drift.set_xticks(poses, labels)
    ax_drift.tick_params(axis="x", labelrotation=12, labelsize=8)
    style_axes(
        ax_drift,
        "Movimento do apoio durante a coleta",
        "Deslocamento máx. (mm)",
        xlabel="Pose e alvo da conexão no drone [x, y, z] (m)",
    )

    finish_figure(fig, output_dir, "position_errors")
    plt.close(fig)
    return output_dir / "position_errors.png"


def plot_shape_errors(rows, poses, output_dir):
    labels = mission_pose_labels(rows)
    world = numbers(rows, "shape_rms_error_m")
    aligned = numbers(rows, "shape_rms_endpoint_aligned_m")
    if all(math.isnan(value) for value in world + aligned):
        return None

    fig, ax = plt.subplots(figsize=(8, 4.8))
    width = 0.36
    ax.bar(
        [pose - width / 2 for pose in poses],
        [value * 100 for value in world],
        width,
        label="Coordenadas globais",
    )
    if not all(math.isnan(value) for value in aligned):
        ax.bar(
            [pose + width / 2 for pose in poses],
            [value * 100 for value in aligned],
            width,
            label="Após alinhar as extremidades",
        )
    ax.set_xticks(poses, labels)
    ax.tick_params(axis="x", labelrotation=12, labelsize=8)
    ax.legend()
    style_axes(
        ax,
        "Erro da forma do cabo",
        "Erro RMS (cm)",
        xlabel="Pose e alvo da conexão no drone [x, y, z] (m)",
    )
    finish_figure(fig, output_dir, "shape_errors")
    plt.close(fig)
    return output_dir / "shape_errors.png"


def plot_angles(rows, poses, output_dir):
    labels = mission_pose_labels(rows)
    alpha = numbers(rows, "alpha_root_measured_circular_mean_deg")
    alpha_theory = numbers(rows, "alpha_root_theory_deg")
    beta = numbers(rows, "beta_root_measured_mean_deg")
    beta_theory = numbers(rows, "beta_root_theory_deg")
    if all(math.isnan(value) for value in beta_theory):
        beta_theory = [-value for value in numbers(rows, "theoretical_endpoint_slope_deg")]
    if all(math.isnan(value) for value in beta_theory):
        beta_theory = [-value for value in numbers(rows, "target_slope_deg")]
    if all(math.isnan(value) for value in alpha + beta):
        return None

    fig, (ax_alpha, ax_beta) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    ax_alpha.plot(poses, alpha, "o-", label="α medido")
    if not all(math.isnan(value) for value in alpha_theory):
        ax_alpha.plot(poses, alpha_theory, "s--", label="α teórico")
    ax_alpha.set_xticks(poses, labels)
    ax_alpha.legend()
    style_axes(ax_alpha, "Ângulo lateral na raiz", "Ângulo α (graus)")

    ax_beta.plot(poses, beta, "o-", label="β medido")
    if not all(math.isnan(value) for value in beta_theory):
        ax_beta.plot(poses, beta_theory, "s--", label="β teórico")
    ax_beta.set_xticks(poses, labels)
    ax_beta.tick_params(axis="x", labelrotation=12, labelsize=8)
    ax_beta.legend()
    style_axes(
        ax_beta,
        "Inclinação do cabo na raiz",
        "Ângulo β (graus)",
        xlabel="Pose e alvo da conexão no drone [x, y, z] (m)",
    )
    finish_figure(fig, output_dir, "angles_all_poses")
    plt.close(fig)
    return output_dir / "angles_all_poses.png"


def plot_tensions(rows, poses, output_dir):
    labels = mission_pose_labels(rows)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.8), sharex=True)
    series = (
        ("anchor_force_measured_mean_N", "anchor_force_theory_N", "Drone", axes[0]),
        ("tip_force_measured_mean_N", "tip_force_theory_N", "Ponta", axes[1]),
    )
    plotted = False
    for measured_key, theory_key, label, ax in series:
        measured = numbers(rows, measured_key)
        theory = numbers(rows, theory_key)
        if all(math.isnan(value) for value in measured):
            ax.text(0.5, 0.5, "Sem dados", ha="center", va="center", transform=ax.transAxes)
            style_axes(ax, f"Tensão no lado {label.lower()}", "Tensão (N)")
            continue
        plotted = True
        ax.plot(poses, measured, "o-", label="Simulação")
        if not all(math.isnan(value) for value in theory):
            ax.plot(poses, theory, "s--", label="Teoria")
        ax.set_xticks(poses, labels)
        ax.tick_params(axis="x", labelrotation=12, labelsize=8)
        ax.legend()
        style_axes(
            ax,
            f"Tensão no lado {label.lower()}",
            "Tensão (N)",
            xlabel="Pose e alvo da conexão no drone [x, y, z] (m)",
        )
    if not plotted:
        plt.close(fig)
        return None
    finish_figure(fig, output_dir, "tensions_all_poses")
    plt.close(fig)
    return output_dir / "tensions_all_poses.png"


def write_angles_tensions_table(rows, output_dir):
    """Write measured/theoretical angles and tensions with signed errors."""
    output_path = output_dir / "angles_tensions_summary.csv"
    fields = [
        "pose", "drone_target_x_m", "drone_target_y_m", "drone_target_z_m",
        "alpha_measured_deg", "alpha_theory_deg", "alpha_error_deg",
        "beta_measured_deg", "beta_theory_deg", "beta_error_deg",
        "drone_tension_measured_N", "drone_tension_theory_N",
        "drone_tension_error_N", "drone_tension_error_pct",
        "tip_tension_measured_N", "tip_tension_theory_N",
        "tip_tension_error_N", "tip_tension_error_pct",
        "drone_force_theory_x_world_N", "drone_force_theory_y_world_N",
        "drone_force_theory_z_world_N", "drone_force_sensor_x_mean_N",
        "drone_force_sensor_y_mean_N", "drone_force_sensor_z_mean_N",
        "drone_force_sensor_frame_id",
    ]

    def value(row, key):
        try:
            return float(row[key])
        except (KeyError, TypeError, ValueError):
            return math.nan

    def tension_error(measured, theory):
        if math.isnan(measured) or math.isnan(theory):
            return math.nan, math.nan
        error = measured - theory
        percent = 100.0 * error / abs(theory) if theory else math.nan
        return error, percent

    with output_path.open("w", newline="", encoding="utf-8") as destination:
        writer = csv.DictWriter(destination, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            alpha = value(row, "alpha_root_measured_circular_mean_deg")
            # In the local cable frame, the theoretical lateral angle is zero.
            alpha_error = (alpha + 180.0) % 360.0 - 180.0 if not math.isnan(alpha) else math.nan
            beta = value(row, "beta_root_measured_mean_deg")
            slope = value(row, "theoretical_endpoint_slope_deg")
            if math.isnan(slope):
                slope = value(row, "target_slope_deg")
            beta_theory = -slope if not math.isnan(slope) else math.nan
            beta_error = beta - beta_theory if not math.isnan(beta) and not math.isnan(beta_theory) else math.nan

            anchor_measured = value(row, "anchor_force_measured_mean_N")
            anchor_theory = value(row, "anchor_force_theory_N")
            anchor_error, anchor_pct = tension_error(anchor_measured, anchor_theory)
            tip_measured = value(row, "tip_force_measured_mean_N")
            tip_theory = value(row, "tip_force_theory_N")
            tip_error, tip_pct = tension_error(tip_measured, tip_theory)

            output = {key: row.get(key, "") for key in fields[:4]}
            output.update({
                "alpha_measured_deg": alpha,
                "alpha_theory_deg": 0.0,
                "alpha_error_deg": alpha_error,
                "beta_measured_deg": beta,
                "beta_theory_deg": beta_theory,
                "beta_error_deg": beta_error,
                "drone_tension_measured_N": anchor_measured,
                "drone_tension_theory_N": anchor_theory,
                "drone_tension_error_N": anchor_error,
                "drone_tension_error_pct": anchor_pct,
                "tip_tension_measured_N": tip_measured,
                "tip_tension_theory_N": tip_theory,
                "tip_tension_error_N": tip_error,
                "tip_tension_error_pct": tip_pct,
                "drone_force_theory_x_world_N": value(row, "anchor_force_theory_x_world_N"),
                "drone_force_theory_y_world_N": value(row, "anchor_force_theory_y_world_N"),
                "drone_force_theory_z_world_N": value(row, "anchor_force_theory_z_world_N"),
                "drone_force_sensor_x_mean_N": value(row, "anchor_sensor_force_x_mean_N"),
                "drone_force_sensor_y_mean_N": value(row, "anchor_sensor_force_y_mean_N"),
                "drone_force_sensor_z_mean_N": value(row, "anchor_sensor_force_z_mean_N"),
                "drone_force_sensor_frame_id": row.get("anchor_sensor_force_frame_id", ""),
            })
            writer.writerow(output)
    return output_path


def plot_angles_tensions_table(rows, output_dir):
    """Render the angle and tension summary as a readable PNG table."""
    output_path = output_dir / "angles_tensions_summary.png"

    def fmt(row, key, scale=1.0):
        try:
            value = float(row[key]) * scale
        except (KeyError, TypeError, ValueError):
            return "—"
        return f"{value:.2f}" if math.isfinite(value) else "—"

    angle_data = []
    tension_data = []
    force_data = []
    for row in rows:
        pose = f"{int(float(row['pose'])):02d}"
        alpha = fmt(row, "alpha_root_measured_circular_mean_deg")
        alpha_theory = fmt(row, "alpha_root_theory_deg")
        beta_theory = fmt(row, "beta_root_theory_deg")
        if beta_theory == "—":
            slope = fmt(row, "theoretical_endpoint_slope_deg")
            if slope == "—":
                slope = fmt(row, "target_slope_deg")
            beta_theory = f"{-float(slope):.2f}" if slope != "—" else "—"
        beta_measured = fmt(row, "beta_root_measured_mean_deg")
        alpha_error = "—"
        if alpha != "—" and alpha_theory != "—":
            error = (float(alpha) - float(alpha_theory) + 180.0) % 360.0 - 180.0
            alpha_error = f"{error:.2f}"
        beta_error = (
            f"{float(beta_measured) - float(beta_theory):.2f}"
            if beta_measured != "—" and beta_theory != "—" else "—"
        )
        angle_data.append([
            pose, alpha, alpha_theory, alpha_error,
            beta_measured, beta_theory, beta_error,
        ])

        tension_data.append([
            pose,
            fmt(row, "anchor_force_measured_mean_N"),
            fmt(row, "anchor_force_theory_N"),
            fmt(row, "anchor_force_bias_N"),
            fmt(row, "anchor_force_error_pct"),
            fmt(row, "tip_force_measured_mean_N"),
            fmt(row, "tip_force_theory_N"),
            fmt(row, "tip_force_bias_N"),
            fmt(row, "tip_force_error_pct"),
        ])
        force_data.append([
            pose,
            fmt(row, "anchor_force_theory_x_world_N"),
            fmt(row, "anchor_force_theory_y_world_N"),
            fmt(row, "anchor_force_theory_z_world_N"),
            fmt(row, "anchor_sensor_force_x_mean_N"),
            fmt(row, "anchor_sensor_force_y_mean_N"),
            fmt(row, "anchor_sensor_force_z_mean_N"),
        ])

    fig, axes = plt.subplots(3, 1, figsize=(16, 8.5))
    fig.suptitle("Resumo dos ângulos e tensões por pose", fontsize=16, fontweight="bold")
    sections = (
        (axes[0], angle_data,
         ["Pose", "α medido (°)", "α teórico (°)", "Erro α (°)",
          "β medido (°)", "β teórico (°)", "Erro β (°)"],
         "Ângulos na raiz"),
        (axes[1], tension_data,
         ["Pose", "Drone med. (N)", "Drone teor. (N)", "Erro (N)", "Erro (%)",
          "Ponta med. (N)", "Ponta teor. (N)", "Erro (N)", "Erro (%)"],
         "Tensões"),
        (axes[2], force_data,
         ["Pose", "Fx teoria mundo", "Fy teoria mundo", "Fz teoria mundo",
          "Fx sensor local", "Fy sensor local", "Fz sensor local"],
         "Componentes no lado do drone (N)"),
    )
    for ax, data, columns, title in sections:
        ax.axis("off")
        ax.set_title(title, loc="left", fontsize=12, fontweight="bold", pad=8)
        table = ax.table(cellText=data, colLabels=columns, cellLoc="center", loc="center")
        table.auto_set_font_size(False)
        table.set_fontsize(9)
        table.scale(1, 1.55)
        for (row_index, _), cell in table.get_celld().items():
            if row_index == 0:
                cell.set_facecolor("#315a7d")
                cell.set_text_props(color="white", weight="bold")
            elif row_index % 2 == 0:
                cell.set_facecolor("#edf2f6")
    fig.text(
        0.5, 0.012,
        "Componentes teóricas em XYZ global; componentes do sensor no referencial "
        "local indicado no CSV. Compare componentes somente após transformar os referenciais.",
        ha="center", fontsize=8,
    )
    fig.tight_layout(rect=(0, 0.04, 1, 0.94), h_pad=1.0)
    fig.savefig(output_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    return output_path


def plot_pose(row, output_path):
    pose = int(float(row["pose"]))
    fig, axes = plt.subplots(2, 2, figsize=(10, 7))

    ax = axes[0, 0]
    position_names = [
        ("root_position_error_rms_m", "Raiz"),
        ("support_position_error_rms_m", "Ponta/apoio"),
    ]
    labels = [name for key, name in position_names if row.get(key)]
    values = [float(row[key]) * 100 for key, _ in position_names if row.get(key)]
    if labels:
        ax.bar(labels, values, color=["#3973ac", "#d47b30"][:len(labels)])
    style_axes(ax, "Posicionamento", "Erro RMS (cm)", xlabel="Extremidade")

    ax = axes[0, 1]
    shape_values = []
    shape_labels = []
    for key, label in (
        ("shape_rms_error_m", "Global"),
        ("shape_rms_endpoint_aligned_m", "Alinhado"),
    ):
        if row.get(key):
            shape_values.append(float(row[key]) * 100)
            shape_labels.append(label)
    if shape_values:
        ax.bar(shape_labels, shape_values, color=["#7c5cbf", "#4d9b73"][:len(shape_values)])
    style_axes(ax, "Forma do cabo", "Erro RMS (cm)", xlabel="Comparação")

    ax = axes[1, 0]
    angle_labels = []
    angle_values = []
    if row.get("alpha_root_measured_circular_mean_deg"):
        angle_labels.append("α medido")
        angle_values.append(float(row["alpha_root_measured_circular_mean_deg"]))
    if row.get("alpha_root_theory_deg"):
        angle_labels.append("α teórico")
        angle_values.append(float(row["alpha_root_theory_deg"]))
    if row.get("beta_root_measured_mean_deg"):
        beta_theory = row.get("beta_root_theory_deg")
        if not beta_theory:
            theoretical_slope = row.get("theoretical_endpoint_slope_deg")
            if not theoretical_slope:
                theoretical_slope = row.get("target_slope_deg")
            beta_theory = -float(theoretical_slope) if theoretical_slope else None
        angle_labels.append("β medido")
        angle_values.append(float(row["beta_root_measured_mean_deg"]))
        if beta_theory is not None:
            angle_labels.append("β teórico")
            angle_values.append(float(beta_theory))
    if angle_values:
        angle_colors = ["#3973ac", "#d47b30", "#999999", "#4d9b73"]
        ax.bar(angle_labels, angle_values, color=angle_colors[:len(angle_values)])
        ax.tick_params(axis="x", rotation=15)
    style_axes(ax, "Ângulos na raiz", "Ângulo (graus)", xlabel="Referência")

    ax = axes[1, 1]
    tension_labels = []
    measured_values = []
    theory_values = []
    for label, measured_key, theory_key in (
        ("Drone", "anchor_force_measured_mean_N", "anchor_force_theory_N"),
        ("Ponta", "tip_force_measured_mean_N", "tip_force_theory_N"),
    ):
        if row.get(measured_key):
            tension_labels.append(label)
            measured_values.append(float(row[measured_key]))
            theory_values.append(float(row[theory_key]) if row.get(theory_key) else math.nan)
    if tension_labels:
        x = list(range(len(tension_labels)))
        ax.bar([value - 0.18 for value in x], measured_values, 0.36, label="Simulação")
        if not all(math.isnan(value) for value in theory_values):
            ax.bar([value + 0.18 for value in x], theory_values, 0.36, label="Teoria")
            ax.legend()
        ax.set_xticks(x, tension_labels)
    style_axes(ax, "Tensões", "Força (N)", xlabel="Sensor")

    target = [row.get(f"drone_target_{axis}_m", "") for axis in "xyz"]
    try:
        x_target, y_target, z_target = (float(value) for value in target)
        target_label = (
            f"alvo XYZ=({x_target:.3f}, {y_target:.3f}, "
            f"{z_target:.3f}) m"
        )
    except (TypeError, ValueError):
        target_label = "alvo XYZ indisponível no relatório"
    fig.suptitle(f"Missão — pose {pose:02d} | {target_label}")
    fig.tight_layout()
    fig.savefig(output_path, dpi=180, bbox_inches="tight")
    return fig


def plot_shape_comparison(row, mission_dir, output_path):
    """Compare the theoretical catenary with averaged measured cable nodes."""
    source_path = mission_dir / row["source_file"]
    with source_path.open(newline="", encoding="utf-8") as source:
        samples = list(csv.DictReader(source))
    if not samples:
        raise ValueError(f"CSV sem amostras para a comparação: {source_path}")

    # Match the validation report's five-second settling exclusion.
    initial_time = float(samples[0]["time_s"])
    samples = [sample for sample in samples
               if float(sample["time_s"]) - initial_time >= 5.0]
    if not samples:
        raise ValueError(f"Sem amostras após estabilização em {source_path}")

    point_samples = [json.loads(sample["cable_points_json"]) for sample in samples]
    point_count = min(len(points) for points in point_samples)
    measured = [
        tuple(
            sum(float(points[index][axis]) for points in point_samples) / len(point_samples)
            for axis in range(3)
        )
        for index in range(point_count)
    ]
    if all(row.get(f"support_target_{axis}_m") for axis in "xyz"):
        support = tuple(float(row[f"support_target_{axis}_m"]) for axis in "xyz")
    else:
        support = tuple(
            sum(float(sample[f"support_connection_{axis}"]) for sample in samples)
            / len(samples)
            for axis in "xyz"
        )
    target_root = tuple(float(row[f"drone_target_{axis}_m"]) for axis in "xyz")
    cable_length = float(row["free_length_theory_m"])
    straight_distance = math.dist(target_root, support)
    catenary_error = None
    try:
        theoretical_waypoint = solve_catenary_between_endpoints(
            target_root, support, cable_length
        )
    except ValueError as error:
        catenary_error = str(error)
        theoretical_waypoint = None

    if theoretical_waypoint is not None:
        theoretical_waypoint.update({
            "support_connection_world": support,
            "support_touchdown_world": support,
            "cable_length_m": cable_length,
            "free_length_m": cable_length,
            "supported_length_m": 0.0,
        })
        theoretical = [
            theoretical_cable_point_from_drone(
                cable_length * index / 200.0,
                theoretical_waypoint,
            )
            for index in range(201)
        ]
        theory_label = "Catenária teórica"
    else:
        # Show the minimum straight span as a feasibility reference so an
        # impossible target pose is visible without aborting the whole mission.
        theoretical = [
            tuple(target_root[axis] + (support[axis] - target_root[axis]) * i / 200.0
                  for axis in range(3))
            for i in range(201)
        ]
        theory_label = "Vão reto mínimo (sem catenária possível)"
    measured_arc = [0.0]
    for first, second in zip(measured, measured[1:]):
        measured_arc.append(
            measured_arc[-1]
            + math.sqrt(sum((a - b) ** 2 for a, b in zip(first, second)))
        )
    measured_length = measured_arc[-1]
    errors = []
    if theoretical_waypoint is not None and measured_length > 0.0:
        for point, arc in zip(measured, measured_arc):
            reference = theoretical_cable_point_from_drone(
                cable_length * arc / measured_length,
                theoretical_waypoint,
            )
            errors.append(math.sqrt(sum((a - b) ** 2 for a, b in zip(point, reference))))
    shape_rms_cm = (
        100.0 * math.sqrt(sum(error * error for error in errors) / len(errors))
        if errors else math.nan
    )
    if catenary_error:
        print(
            f"Aviso: pose {int(float(row['pose'])):02d} sem catenária teórica: "
            f"vão reto={straight_distance:.4f} m, cabo livre={cable_length:.4f} m."
        )

    fig = plt.figure(figsize=(8, 6.5))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(*zip(*theoretical), color="#e07a28", linewidth=2.5,
            linestyle="--", label=theory_label)
    ax.plot(*zip(*measured), color="#286a9b", linewidth=2,
            marker="o", markersize=2.5, label="Cabo medido (média)")
    ax.scatter(*support, color="#333333", marker="s", s=45, label="Conexão no poste")
    ax.scatter(*measured[0], color="#286a9b", marker="o", s=40, label="Raiz medida / drone")
    ax.scatter(*theoretical[0], color="#e07a28", marker="^", s=45, label="Raiz teórica")
    if catenary_error:
        subtitle = (
            f"Sem solução: vão reto {straight_distance:.3f} m > "
            f"cabo livre {cable_length:.3f} m"
        )
    else:
        subtitle = f"RMS entre pontos: {shape_rms_cm:.2f} cm"
    ax.set_title(f"Pose {int(float(row['pose'])):02d}: catenária teórica × real\n{subtitle}")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.legend(loc="best", fontsize=8)
    ax.grid(True, alpha=0.3)

    # Keep the 3D axes visually balanced so the shape difference is legible.
    all_points = measured + theoretical
    ranges = [max(p[i] for p in all_points) - min(p[i] for p in all_points) for i in range(3)]
    centers = [(max(p[i] for p in all_points) + min(p[i] for p in all_points)) / 2
               for i in range(3)]
    half_range = max(max(ranges) / 2, 0.05)
    ax.set_xlim(centers[0] - half_range, centers[0] + half_range)
    ax.set_ylim(centers[1] - half_range, centers[1] + half_range)
    ax.set_zlim(centers[2] - half_range, centers[2] + half_range)
    fig.tight_layout()
    fig.savefig(output_path, dpi=180, bbox_inches="tight")
    return fig


def generate_plots(mission_dir, output_dir=None):
    report = mission_dir / "catenary_validation.csv"
    if not report.is_file():
        validator = PACKAGE_ROOT / "pacote_do_drone" / "validate_catenary.py"
        if not validator.is_file():
            raise FileNotFoundError(f"Relatório não encontrado e validador ausente: {report}")
        environment = os.environ.copy()
        python_path = str(PACKAGE_ROOT)
        if environment.get("PYTHONPATH"):
            python_path += os.pathsep + environment["PYTHONPATH"]
        environment["PYTHONPATH"] = python_path
        command = [sys.executable, str(validator), str(mission_dir)]
        mission_parameters = mission_dir / "parameters_used.json"
        if mission_parameters.is_file():
            command.extend(("--parameters", str(mission_parameters)))
        elif PARAMETERS_FILE.is_file():
            command.extend(("--parameters", str(PARAMETERS_FILE)))
        print(f"Relatório ainda não existe; analisando os CSVs de {mission_dir.name}...")
        subprocess.run(command, check=True, cwd=PROJECT_ROOT, env=environment)
        if not report.is_file():
            raise FileNotFoundError(f"O validador não criou o relatório esperado: {report}")
    rows = read_report(report)
    poses = mission_pose_numbers(rows)
    output_dir = output_dir or mission_dir
    output_dir.mkdir(parents=True, exist_ok=True)

    generated = []
    generated.append(write_angles_tensions_table(rows, output_dir))
    generated.append(plot_angles_tensions_table(rows, output_dir))
    for plotter in (
        plot_position_errors,
        plot_shape_errors,
        plot_angles,
        plot_tensions,
    ):
        path = plotter(rows, poses, output_dir)
        if path:
            generated.append(path)
            paired_pdf = path.with_suffix(".pdf")
            if paired_pdf.is_file():
                generated.append(paired_pdf)

    per_pose_dir = output_dir / "per_pose_graphs"
    per_pose_dir.mkdir(parents=True, exist_ok=True)
    pdf_path = output_dir / "validation_per_pose.pdf"
    with PdfPages(pdf_path) as pdf:
        for row in rows:
            pose = int(float(row["pose"]))
            fig = plot_pose(row, per_pose_dir / f"pose_{pose:02d}.png")
            pdf.savefig(fig, bbox_inches="tight")
            plt.close(fig)
    generated.append(pdf_path)
    generated.extend(sorted(per_pose_dir.glob("pose_*.png")))

    shape_dir = output_dir / "shape_comparison"
    shape_dir.mkdir(parents=True, exist_ok=True)
    shape_pdf = output_dir / "catenary_shape_comparison.pdf"
    with PdfPages(shape_pdf) as pdf:
        for row in rows:
            pose = int(float(row["pose"]))
            fig = plot_shape_comparison(
                row,
                mission_dir,
                shape_dir / f"pose_{pose:02d}_theory_vs_measured.png",
            )
            pdf.savefig(fig, bbox_inches="tight")
            plt.close(fig)
    generated.append(shape_pdf)
    generated.extend(sorted(shape_dir.glob("pose_*_theory_vs_measured.png")))
    return generated


def main():
    parser = argparse.ArgumentParser(
        description="Gera gráficos de validação para uma missão de catenária."
    )
    parser.add_argument(
        "--mission",
        help="Número (9), nome (mission_009) ou caminho da missão. Sem opção, pergunta ou usa a mais recente.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Pasta de saída; por padrão, usa a pasta da missão escolhida.",
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="Lista as missões que têm relatório ou CSVs de poses e encerra.",
    )
    args = parser.parse_args()
    if args.list:
        available = mission_directories()
        if not available:
            print(f"Nenhuma missão com relatório em {VALIDATION_ROOT}")
            return
        for _, path in available:
            status = "" if (path / "catenary_validation.csv").is_file() else " (relatório será gerado)"
            print(f"{path.name}{status}")
        return

    mission_dir = choose_mission(args.mission)
    output_dir = args.output_dir.expanduser() if args.output_dir else mission_dir
    generated = generate_plots(mission_dir, output_dir)
    print(f"Gráficos da {mission_dir.name} salvos em {output_dir}:")
    for path in generated:
        print(f"  {path}")


if __name__ == "__main__":
    main()
