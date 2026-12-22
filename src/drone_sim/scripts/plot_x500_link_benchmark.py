"""Plot X500 orbit paths, tracking metrics, cable tension, and RTF."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


COLORS = ("#1f6593", "#c15137")
LAP_NAMES = ("CCW (high)", "CW (low)")


def read_rows(path):
    if not path.is_file():
        return []
    with path.open() as handle:
        return [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(handle)]


def completed_laps(record):
    return sum(bool(p.get("completed_orbit"))
               for p in record.get("orbit", {}).get("phases", []))


def plot(campaign, output, followup=None):
    baseline = json.loads((campaign / "summary.json").read_text())
    by_count = {run["links"]: (run, campaign) for run in baseline}
    if followup is not None:
        for run in json.loads((followup / "summary.json").read_text()):
            previous = by_count.get(run["links"], ({}, campaign))[0]
            if previous.get("status") != "complete" and (
                run["status"] == "complete" or completed_laps(run) > completed_laps(previous)
            ):
                by_count[run["links"]] = (run, followup)
    sources = [by_count[n] for n in sorted(by_count)]
    runs = [run for run, _ in sources]
    fig, axes = plt.subplots(2, len(runs), figsize=(3.65 * len(runs), 6.25), squeeze=False,
                             constrained_layout=True)
    signal_fig, signal_axes = plt.subplots(2, 2, figsize=(10.2, 6.4),
                                           constrained_layout=True)
    run_colors = ("#1f6593", "#b9512b", "#498063")
    for i, (run, source) in enumerate(sources):
        path_ax, height_ax = axes[:, i]
        path_ax.set_title(f'{run["links"]} links ({run["status"].replace("_", " ")})')
        path_ax.set(xlabel="Relative X (m)", ylabel="Relative Y (m)", aspect="equal")
        height_ax.set(xlabel="Time from lap start (s)", ylabel="World Z (m)")
        for ax in (path_ax, height_ax):
            ax.grid(alpha=.22)
        capture = source / f'n{run["links"]:02d}' / "capture"
        rows = read_rows(capture / "measurements.csv")
        phases = run["orbit"].get("phases", [])
        if not rows or not phases:
            for ax in (path_ax, height_ax):
                ax.text(.5, .5, "No orbital data", transform=ax.transAxes, ha="center")
            continue
        anchor = phases[0]["anchor_world_m"]
        theta = np.linspace(0, 2*np.pi, 200)
        radius = phases[0]["radius_reference_m"]
        path_ax.plot(radius*np.cos(theta), radius*np.sin(theta), "--", color=".6", lw=1)
        path_ax.plot(0, 0, "k+", label="Anchor")
        for j, phase in enumerate(phases):
            data = [r for r in rows if phase["start_ns"] <= r["sim_time_ns"] <= phase["end_ns"]]
            if not data:
                continue
            x, y, z, t = ([r[key] for r in data] for key in ("x_m", "y_m", "z_m", "sim_time_ns"))
            path_ax.plot(np.array(x)-anchor[0], np.array(y)-anchor[1], color=COLORS[j],
                         label=LAP_NAMES[j])
            elapsed = (np.array(t) - phase["start_ns"]) * 1e-9
            height_ax.plot(elapsed, z, color=COLORS[j])
            height_ax.axhline(phase["altitude_reference_m"], color=COLORS[j], ls="--", lw=.8)
            relative_time = (np.array(t) - phases[0]["start_ns"]) * 1e-9
            for k, end in enumerate(("drone", "anchor")):
                for m, kind in enumerate(("az", "el")):
                    angle = np.array([d[f"{end}_{kind}_deg"] for d in data])
                    if kind == "az":
                        # Break the curve at the principal-angle discontinuity.
                        breaks = np.flatnonzero(np.abs(np.diff(angle)) > 180) + 1
                        angle[breaks] = np.nan
                    signal_axes[m, k].plot(
                        relative_time, angle, color=run_colors[i % len(run_colors)],
                        linestyle="-" if j == 0 else "--", linewidth=1.2,
                        label=f'{run["links"]} links' if j == 0 else None,
                    )
        path_ax.legend(fontsize=7, loc="lower right")
    fig.savefig(output / "x500_link_paths.pdf")
    plt.close(fig)
    for m, label in enumerate(("Azimuth (deg)", "Elevation (deg)")):
        for k, end in enumerate(("Drone", "Anchor")):
            ax = signal_axes[m, k]
            ax.set(title=end, xlabel="Time from first lap (s)", ylabel=label)
            ax.grid(alpha=.22)
            if ax.get_legend_handles_labels()[0]:
                ax.legend(fontsize=8)
            else:
                ax.text(.5, .5, "No orbital data", transform=ax.transAxes, ha="center")
    signal_fig.savefig(output / "x500_link_angles.pdf")
    plt.close(signal_fig)

    fig, axes = plt.subplots(2, 2, figsize=(10.2, 6.3), constrained_layout=True)
    counts = np.arange(len(runs))
    for ax, key, label in (
        (axes[0, 0], "rtf", "RTF (sim / wall)"),
        (axes[0, 1], "radius_error_rms_m", "Radial error RMS (cm)"),
        (axes[1, 0], "drone", "Drone axial force: mean (N)"),
        (axes[1, 1], "anchor", "Anchor axial force: mean (N)"),
    ):
        for j in range(2):
            for i, run in enumerate(runs):
                phases = run["orbit"].get("phases", [])
                p = phases[j] if j < len(phases) else {}
                value = (p.get("tension", {}).get(key, {}).get("axial_mean_n")
                         if key in ("drone", "anchor") else p.get(key))
                if p and not p.get("completed_orbit"):
                    if (p["end_ns"] - p["start_ns"]) < 2e9:
                        value = None
                if value is not None:
                    height = 100 * value if key == "radius_error_rms_m" else value
                    ax.bar(i + (j-.5)*.34, height, width=.29, color=COLORS[j], alpha=.9,
                           hatch="///" if not p.get("completed_orbit") else None,
                           label=LAP_NAMES[j] if LAP_NAMES[j] not in
                           ax.get_legend_handles_labels()[1] else None)
                else:
                    ax.text(i + (j-.5)*.34, .035, "n/a",
                            transform=ax.get_xaxis_transform(), ha="center", fontsize=7)
        ax.set_xticks(counts, [run["links"] for run in runs])
        ax.set_xlim(-0.45, len(runs) - 0.55)
        ax.set(xlabel="Links", ylabel=label)
        ax.grid(axis="y", alpha=.22)
    axes[0, 0].axhline(1, color=".5", linestyle="--", lw=1)
    if axes[0, 0].get_legend_handles_labels()[0]:
        axes[0, 0].legend()
    fig.savefig(output / "x500_link_metrics.pdf")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--followup", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    plot(args.campaign, args.output, args.followup)


if __name__ == "__main__":
    main()
