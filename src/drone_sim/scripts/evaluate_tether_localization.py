"""Compare tether-only endpoint estimates with synchronized Gazebo ground truth."""

import argparse
import csv
import json
import math
from pathlib import Path
import statistics

from drone_sim.tether_angle_geometry import angles_deg
from drone_sim.tether_localization import estimate_catenary, estimate_trigonometric
from drone_sim.tether_localization import ideal_end_directions


def vector(row, prefix, suffix=""):
    return tuple(float(row[f"{prefix}{axis}{suffix}"]) for axis in "xyz")


def evaluate(directory, length, phase_name="localization_hover"):
    flight = json.loads((directory / "phases.json").read_text())
    phase, = [p for p in flight["phases"] if p["name"] == phase_name]
    orbit = "radius_reference_m" in phase
    if orbit:
        radius = phase["radius_reference_m"]
        altitude = phase["altitude_reference_m"]
        cx, cy, _ = phase["anchor_world_m"]
    output = directory / "localization.csv"
    rows = []
    with (directory / "measurements.csv").open(newline="") as handle:
        for row in csv.DictReader(handle):
            stamp = int(row["sim_time_ns"])
            if not phase["start_ns"] <= stamp <= phase["end_ns"]:
                continue
            truth = tuple(b-a for a, b in zip(vector(row, "anchor_mount_", "_m"),
                                               vector(row, "drone_mount_", "_m")))
            drone = vector(row, "drone_world_")
            anchor = vector(row, "anchor_world_")
            trig = estimate_trigonometric(length, drone)
            try:
                cate, scale = estimate_catenary(length, anchor, drone)
            except ValueError:
                cate, scale = (math.nan,) * 3, math.nan
            values = {
                "hover_s": (stamp - phase["start_ns"]) * 1e-9,
                "slack_m": length - math.hypot(*truth),
                "floor_clearance_lower_bound_m": float(row["floor_clearance_lower_bound_m"]),
                "catenary_scale_m": scale,
                "opposite_bearing_error_deg": abs(math.degrees(math.remainder(
                    math.atan2(-drone[1], -drone[0]) - math.atan2(anchor[1], anchor[0]),
                    math.tau))),
                **{f"body_{a}_m": float(row[f"{a}_m"]) for a in "xyz"},
            }
            if orbit:
                time_s = values["hover_s"]
                theta = (phase["theta_start_rad"]
                         + phase["direction"] * phase["speed_reference_m_s"] * time_s / radius)
                reference = (cx + radius * math.cos(theta),
                             cy + radius * math.sin(theta), altitude)
                body = vector(values, "body_", "_m")
                values.update(
                    body_radius_m=math.hypot(body[0] - cx, body[1] - cy),
                    body_radial_error_m=math.hypot(body[0] - cx, body[1] - cy) - radius,
                    body_altitude_error_m=body[2] - reference[2],
                    body_reference_error_3d_m=math.dist(body, reference),
                    **{f"body_ref_{a}_m": x for a, x in zip("xyz", reference)},
                )
                try:
                    expected = ideal_end_directions(length, truth)
                except ValueError:
                    expected = [(math.nan,) * 3] * 2
                for end, direction, ideal in zip(("anchor", "drone"), (anchor, drone), expected):
                    az, el = angles_deg(direction)
                    az_ref, el_ref = angles_deg(ideal)
                    values.update({
                        f"{end}_az_world_deg": az, f"{end}_el_world_deg": el,
                        f"{end}_ideal_az_deg": az_ref, f"{end}_ideal_el_deg": el_ref,
                        f"{end}_az_error_deg": math.remainder(az - az_ref, 360),
                        f"{end}_el_error_deg": el - el_ref,
                    })
            for model, point in (("truth", truth), ("trig", trig), ("catenary", cate)):
                values.update({f"{model}_{a}_m": x for a, x in zip("xyz", point)})
                if model != "truth":
                    errors = tuple(a-b for a, b in zip(point, truth))
                    values.update({f"{model}_error_{a}_m": x for a, x in zip("xyz", errors)})
                    values[f"{model}_error_3d_m"] = math.hypot(*errors)
            rows.append(values)
    if not rows:
        raise ValueError("No synchronized rows in the requested phase.")
    with output.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    body_mean = tuple(statistics.mean(r[f"body_{a}_m"] for r in rows) for a in "xyz")
    summary = {
        "samples": len(rows),
        "duration_s": rows[-1]["hover_s"] - rows[0]["hover_s"],
        "target_world_m": phase["target_world_m"],
        "body_world_mean_m": body_mean,
        "body_max_excursion_m": max(
            math.dist(vector(r, "body_", "_m"), body_mean) for r in rows
        ),
        "deployed_length_m": length,
        "slack_min_m": min(r["slack_m"] for r in rows),
        "slack_mean_m": statistics.mean(r["slack_m"] for r in rows),
        "floor_clearance_lower_bound_m": min(r["floor_clearance_lower_bound_m"] for r in rows),
        "opposite_bearing_mean_error_deg": statistics.mean(
            r["opposite_bearing_error_deg"] for r in rows
        ),
    }
    if orbit:
        summary["phase"] = phase_name
        summary["orbit"] = {
            "reference_completed": phase["reference_completed"],
            "measured_sweep_deg": phase["measured_sweep_deg"],
            "radius_reference_m": radius,
            "altitude_reference_m": altitude,
            "altitude_mean_m": body_mean[2],
            "radial_rmse_m": rms(rows, "body_radial_error_m"),
            "altitude_rmse_m": rms(rows, "body_altitude_error_m"),
            "altitude_min_m": min(r["body_z_m"] for r in rows),
            "altitude_max_m": max(r["body_z_m"] for r in rows),
            "timed_reference_rmse_3d_m": rms(rows, "body_reference_error_3d_m"),
            "samples_with_positive_clearance_bound": sum(
                r["floor_clearance_lower_bound_m"] > 0 for r in rows),
            "ideal_elevation_rmse_deg": {
                end: rms(rows, f"{end}_el_error_deg") for end in ("anchor", "drone")
            },
            "ideal_azimuth_rmse_deg": {
                end: rms(rows, f"{end}_az_error_deg") for end in ("anchor", "drone")
            },
        }
    else:
        summary["slack_clear_hover"] = (summary["slack_min_m"] > 0.01
                                        and summary["floor_clearance_lower_bound_m"] > 0
                                        and summary["body_max_excursion_m"] < 0.15
                                        and summary["duration_s"] >= 14.8)
    common = [r for r in rows if math.isfinite(r["catenary_error_3d_m"])]
    common_clear = [r for r in common if r["floor_clearance_lower_bound_m"] > 0]
    if orbit:
        summary["orbit"]["common_clear_samples"] = len(common_clear)
    for model in ("trig", "catenary"):
        valid = [r for r in rows if math.isfinite(r[f"{model}_error_3d_m"])]
        errors = [r[f"{model}_error_3d_m"] for r in valid]
        metrics = summary[model] = {"valid_samples": len(valid)}
        if errors:
            metrics.update(rmse_3d_m=math.sqrt(statistics.mean(e*e for e in errors)),
                           max_3d_m=max(errors),
                           bias_xyz_m=[statistics.mean(
                               r[f"{model}_error_{a}_m"] for r in valid) for a in "xyz"],
                           rmse_xyz_m=[math.sqrt(statistics.mean(
                               r[f"{model}_error_{a}_m"]**2 for r in valid)) for a in "xyz"])
        if common:
            metrics["common_rmse_3d_m"] = math.sqrt(statistics.mean(
                r[f"{model}_error_3d_m"]**2 for r in common))
        if orbit:
            metrics["common_clear_rmse_3d_m"] = rms(common_clear, f"{model}_error_3d_m")
    (directory / "localization_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return summary


def rms(rows, key):
    values = [r[key] for r in rows if math.isfinite(r[key])]
    return math.sqrt(statistics.mean(v*v for v in values)) if values else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--length", type=float, default=2.4)
    parser.add_argument("--phase", choices=("localization_hover", "localization_orbit"),
                        default="localization_hover")
    args = parser.parse_args()
    evaluate(args.directory, args.length, args.phase)


if __name__ == "__main__":
    main()
