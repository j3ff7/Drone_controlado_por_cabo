#!/usr/bin/env python3
"""Generate a deterministic, screened catenary pose bank."""

import argparse
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


PROJECT_ROOT = Path(__file__).resolve().parents[3]
PACKAGE_ROOT = PROJECT_ROOT / "src" / "pacote_do_drone"
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from pacote_do_drone.catenary import catenary_parameters_path
from pacote_do_drone.pose_bank import default_bank_path, generate_pose_bank


def plot_bank(bank, output_path):
    poses = bank["poses"]
    fields = (
        ("slack_m", "Cabo slack (m)"),
        ("horizontal_distance_m", "Distância horizontal (m)"),
        ("theoretical_endpoint_slope_deg", "Inclinação na raiz (graus)"),
        ("theoretical_anchor_tension_N", "Tensão teórica na raiz (N)"),
    )
    fig, axes = plt.subplots(2, 2, figsize=(10, 7))
    for ax, (field, label) in zip(axes.flat, fields):
        ax.hist([pose[field] for pose in poses], bins="auto", color="#3572A5")
        ax.set_xlabel(label)
        ax.set_ylabel("Quantidade de poses")
        ax.grid(True, alpha=0.25)
    fig.suptitle(f"Banco {bank['bank_id']} — {bank['valid_count']} poses")
    fig.tight_layout()
    fig.savefig(output_path, dpi=160, bbox_inches="tight")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Gera um banco reproduzível de poses. Os limites do workspace e "
            "a tensão máxima precisam ser fornecidos explicitamente."
        )
    )
    parser.add_argument("--count", type=int, default=25)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument(
        "--workspace",
        type=float,
        nargs=6,
        metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX", "Z_MIN", "Z_MAX"),
        help="Limites seguros do ponto de conexão do cabo no drone, em metros.",
    )
    parser.add_argument("--max-tension-n", type=float, default=None)
    parser.add_argument("--max-attempts", type=int, default=None)
    parser.add_argument("--output", type=Path, default=default_bank_path())
    parser.add_argument(
        "--parameters",
        type=Path,
        default=None,
        help="Arquivo de parâmetros físicos da simulação.",
    )
    args = parser.parse_args()
    parameter_path = args.parameters or catenary_parameters_path()
    with parameter_path.open(encoding="utf-8") as source:
        configuration = json.load(source).get("pose_generation", {})
    workspace_values = args.workspace or configuration.get(
        "workspace_bounds_world_m"
    )
    if workspace_values is None:
        parser.error(
            "Defina pose_generation.workspace_bounds_world_m no JSON ou informe "
            "--workspace X_MIN X_MAX Y_MIN Y_MAX Z_MIN Z_MAX."
        )
    if args.max_tension_n is None:
        args.max_tension_n = configuration.get(
            "maximum_theoretical_anchor_tension_N"
        )
    if args.max_tension_n is None:
        parser.error(
            "Defina pose_generation.maximum_theoretical_anchor_tension_N no JSON "
            "ou informe --max-tension-n."
        )
    if len(workspace_values) != 6:
        parser.error("O workspace precisa conter os seis limites X/Y/Z.")
    bounds = {
        "x": (workspace_values[0], workspace_values[1]),
        "y": (workspace_values[2], workspace_values[3]),
        "z": (workspace_values[4], workspace_values[5]),
    }
    bank = generate_pose_bank(
        count=args.count,
        generation_seed=args.seed,
        workspace_bounds=bounds,
        max_tension_n=args.max_tension_n,
        parameters_path=parameter_path,
        max_attempts=args.max_attempts,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as target:
        json.dump(bank, target, indent=2, ensure_ascii=False)
        target.write("\n")
    plot_path = args.output.with_name("pose_bank_distribution.png")
    plot_bank(bank, plot_path)
    print(
        f"Banco salvo: {args.output}\n"
        f"Poses válidas: {bank['valid_count']}\n"
        f"Tentativas: {bank['attempted_count']} | rejeitadas: "
        f"{bank['rejected_count']}\n"
        f"Seed de geração: {bank['generation_seed']}\n"
        f"Distribuição: {plot_path}"
    )
    if bank["rejected_by_reason"]:
        print("Rejeições por motivo:")
        for reason, number in sorted(bank["rejected_by_reason"].items()):
            print(f"  {reason}: {number}")


if __name__ == "__main__":
    main()
