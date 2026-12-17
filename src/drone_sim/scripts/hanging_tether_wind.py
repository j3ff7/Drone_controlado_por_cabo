"""Record a Gazebo Garden wind pulse on the cable, not on the proof mass."""

import argparse
import csv
import json
import math
from pathlib import Path
import re
import statistics
import subprocess
import sys
import xml.etree.ElementTree as ET

import hanging_tether_tension as bench

WIND_TOPIC = f"/world/{bench.WORLD}/wind"
ON_S = 6.0
OFF_S = 36.0
RISE_S = 0.25
SCALE = 1.0
PROOF_MASS_KG = 0.10


def add_wind(world_file):
    tree = ET.parse(world_file)
    world = tree.find("world")
    bench.add(bench.add(world, "wind"), "linear_velocity", "0 0 0")
    system = bench.add(
        world,
        "plugin",
        filename="gz-sim-wind-effects-system",
        name="gz::sim::systems::WindEffects",
    )
    bench.add(system, "force_approximation_scaling_factor", str(SCALE))
    horizontal = bench.add(system, "horizontal")
    for key in ("magnitude", "direction"):
        bench.add(bench.add(horizontal, key), "time_for_rise", str(RISE_S))
    bench.add(bench.add(system, "vertical"), "time_for_rise", str(RISE_S))
    for model in world.findall("model"):
        for link in model.findall("link"):
            exposed = model.get("name") == "tether" and link.get("name").startswith("segment_")
            flag = link.find("enable_wind")
            if flag is None:
                flag = bench.add(link, "enable_wind")
            flag.text = str(exposed).lower()
    ET.indent(tree)
    tree.write(world_file, encoding="utf-8", xml_declaration=True)


class WindPulse:
    def __init__(self, speed):
        self.speed = speed
        self.events = []
        self.schedule = [(ON_S, True), (OFF_S, False)]

    def __call__(self, sim_time, env):
        if not self.schedule or sim_time < self.schedule[0][0]:
            return
        requested, enabled = self.schedule.pop(0)
        speed = self.speed if enabled else 0.0
        command = f"linear_velocity: {{x: {speed}}}, enable_wind: {str(enabled).lower()}"
        subprocess.run(
            [
                "gz",
                "topic",
                "--force-version",
                "12",
                "-t",
                WIND_TOPIC,
                "-m",
                "gz.msgs.Wind",
                "-p",
                command,
            ],
            env=env,
            check=True,
            timeout=5,
        )
        # The service reports the accepted seed and enable flag, not the filtered velocity.
        reply = subprocess.check_output(
            [
                "gz",
                "service",
                "--force-version",
                "12",
                "-s",
                WIND_TOPIC + "_info",
                "--reqtype",
                "gz.msgs.Empty",
                "--reptype",
                "gz.msgs.Wind",
                "--timeout",
                "2000",
                "--req",
                "",
            ],
            env=env,
            text=True,
            timeout=5,
        )
        reported = re.search(r"\bx:\s*([-+\d.eE]+)", reply)
        actual_speed = float(reported[1]) if reported else 0.0
        actual_enabled = "enable_wind: true" in reply
        if (
            "linear_velocity" not in reply
            or actual_enabled != enabled
            or abs(actual_speed - speed) > 1e-6
        ):
            raise RuntimeError(f"Gazebo did not acknowledge the wind command: {reply.strip()}")
        self.events.append((requested, sim_time, int(enabled), speed))
        print(
            f"Wind {'on' if enabled else 'off'} at {sim_time:.3f} s (command {speed:g} m/s).",
            flush=True,
        )


def read_csv(path):
    with path.open() as stream:
        return [
            {key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)
        ]


def phases(output, duration):
    poses = read_csv(output / "poses.csv")
    upper = read_csv(output / "upper_wrench.csv")
    lower = read_csv(output / "lower_wrench.csv")
    angles = read_csv(output / "upper_angles.csv")
    result = {}
    for name, start, end in (
        ("calm", ON_S - 5, ON_S),
        ("wind", OFF_S - 5, OFF_S),
        ("recovery", duration - 5, duration),
    ):

        def window(rows):
            return [row for row in rows if start <= row["sim_s"] < end]

        ps, us, ls, azel = map(window, (poses, upper, lower, angles))
        if not all((ps, us, ls, azel)):
            raise RuntimeError(f"Incomplete {name} window.")
        x = [row["mass_x_m"] for row in ps]
        result[name] = {
            "window_s": [start, end],
            "mass_x_mean_m": statistics.mean(x),
            "mass_x_peak_abs_m": max(map(abs, x)),
            "upper_force_x_mean_n": statistics.mean(row["fx_n"] for row in us),
            "upper_axial_mean_n": statistics.mean(row["axial_n"] for row in us),
            "lower_axial_mean_n": statistics.mean(row["axial_n"] for row in ls),
            "upper_elevation_mean_deg": statistics.mean(row["elevation_deg"] for row in azel),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed", type=float, default=4.0, help="Wind along world +X, in m/s.")
    parser.add_argument(
        "--duration", type=float, default=110.0, help="Total simulated seconds."
    )
    parser.add_argument(
        "--gui", action="store_true", help="Open the Gazebo GUI during automatic recording."
    )
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be positive and finite")
    if not math.isfinite(args.duration) or args.duration <= OFF_S + 5:
        parser.error("--duration must leave more than five seconds for recovery")

    output = args.output.resolve()
    output.mkdir(parents=True)
    physical = bench.build(output, True, 0.0, PROOF_MASS_KG, 0.30, 0.05)
    physical.update(tilt_deg=0.0, duration_s=args.duration)
    add_wind(output / "world.sdf")
    config = bench.upper_angle_config()
    (output / "upper_angle_sensor.json").write_text(json.dumps(config, indent=2) + "\n")
    pulse = WindPulse(args.speed)
    with bench.angle_recorder(config) as (feed, samples):
        messages = bench.capture(
            output, True, args.duration, PROOF_MASS_KG, feed, pulse, args.gui
        )
    bench.write_csv(
        output / "wind_commands.csv",
        ("scheduled_sim_s", "trigger_sim_s", "enabled", "seed_x_mps"),
        pulse.events,
    )
    result = bench.report(
        output, physical, messages, args.duration, None, samples, static_check=False
    )
    result["wind"] = {
        "topic": WIND_TOPIC,
        "seed_x_mps": args.speed,
        "rise_time_s": RISE_S,
        "force_scale": SCALE,
        "proof_mass_exposed": False,
    }
    phase = phases(output, args.duration)
    result["phases"] = phase
    nominal_drag = physical["mass_kg"] * args.speed * SCALE
    result["wind"]["expected_steady_upper_fx_n"] = nominal_drag
    checks = result["checks"]
    checks["wind_switches_acknowledged"] = len(pulse.events) == 2
    checks["mass_stayed_attached"] = result["swing"]["max_joint_position_error_m"] < 0.001
    checks["mass_deflects_downwind"] = (
        phase["wind"]["mass_x_mean_m"] - phase["calm"]["mass_x_mean_m"]
    ) > 0.02
    checks["upper_horizontal_force_matches_plugin_steady_load"] = (
        abs(phase["wind"]["upper_force_x_mean_n"] - nominal_drag) < 0.05 * nominal_drag
    )
    checks["swing_decays_after_wind_off"] = (
        phase["recovery"]["mass_x_peak_abs_m"] < 0.25 * phase["wind"]["mass_x_peak_abs_m"]
    )
    for label in ("upper", "lower"):
        expected = physical[f"expected_{label}_n"]
        for name in ("calm", "recovery"):
            checks[f"{name}_{label}_force_near_static"] = (
                abs(phase[name][f"{label}_axial_mean_n"] - expected) < 0.02 * expected
            )
    result["passed"] = all(checks.values())
    (output / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
