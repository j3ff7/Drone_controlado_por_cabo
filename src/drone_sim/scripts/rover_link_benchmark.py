"""Run the existing rover tests serially and record RTF, progress and DART crashes."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import statistics
import subprocess
import sys
import time
import uuid

from drone_sim.rover_tether_world import LINK_LENGTH_M, TETHER_CASES
from record_rover_experiment import finished, stop


SCENARIOS = {
    "fixed_symmetric": ("symmetric", "orbit", "fixed"),
    "fixed_asymmetric": ("asymmetric", "orbit", "fixed"),
    "tangent_symmetric": ("symmetric", "orbit", "tangent"),
    "tangent_asymmetric": ("asymmetric", "orbit", "tangent"),
    "near_taut": ("asymmetric", "near_taut", "fixed"),
    "floor_contact": ("asymmetric", "floor_contact", "fixed"),
    "ellipse": ("asymmetric", "ellipse", "fixed"),
}
SCRIPTS = Path(__file__).resolve().parent
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def timestamp(value):
    return float(value.get("sec", 0)) + float(value.get("nsec", 0)) / 1e9


def rows(path):
    if not path.exists():
        return []
    with path.open() as handle:
        return [row for row in csv.DictReader(handle) if None not in row.values()]


def read_stats(path):
    data = []
    with path.open() as handle:
        for line in handle:
            try:
                sample = json.loads(line)
                sim = timestamp(sample.get("simTime", {}))
                real = timestamp(sample.get("realTime", {}))
                if real > 0 and (not data or (sim > data[-1][0] and real > data[-1][1])):
                    data.append((sim, real))
            except (ValueError, TypeError, AttributeError):
                continue
    return data


def rtf_metrics(stats, motion):
    """Use the unpaused interval, and separate timed movement from startup."""
    if len(stats) < 2:
        return {}
    first, last = stats[0], stats[-1]
    metrics = {"rtf_observed": ((last[0] - first[0]) / (last[1] - first[1])),
               "observed_sim_s": last[0]}
    if motion:
        start = int(motion[0]["sim_time_ns"]) / 1e9
        end = int(motion[-1]["sim_time_ns"]) / 1e9
        active = [(s, w) for s, w in stats if start <= s <= end]
        if len(active) >= 2:
            a, b = active[0], active[-1]
            dt = [((b1-a1)/(b2-a2)) for (a1, a2), (b1, b2) in zip(active, active[1:])
                  if b2 > a2]
            if dt:
                metrics.update(rtf_motion=(b[0]-a[0])/(b[1]-a[1]),
                               rtf_motion_interval_median=statistics.median(dt),
                               timed_motion_sim_s=b[0]-a[0])
    return metrics


def run(directory, scenario, count, *, timeout, domain, uncapped, neutral_frames,
        record_geometry=False):
    case, mode, heading = SCENARIOS[scenario]
    directory.mkdir()
    motion_path = directory / "motion.csv"
    measurements_path = directory / "measurements.csv"
    stats_path = directory / "stats.jsonl"
    artifacts = directory / "world"
    env = dict(os.environ, GZ_PARTITION=f"rover_sweep_{uuid.uuid4().hex}", ROS_DOMAIN_ID=domain)
    env["ROS_LOG_DIR"] = str(directory / "ros_logs")
    processes = []
    done = False
    reason = ""
    launch_exit = None
    commands = {
        "stats": ["gz", "topic", "--force-version", "12", "-e", "--json-output",
                  "-t", "/world/rover_orbit/stats"],
        "measurements": [sys.executable, str(SCRIPTS / "check_rover_tether.py"),
                         str(measurements_path), "--tether-case", case, "--tether-links", str(count),
                         "--duration", "600", "--startup-timeout", "120"],
    }
    if mode in ("floor_contact", "ellipse"):
        commands["contacts"] = [sys.executable, str(SCRIPTS / "log_rover_floor_contacts.py"),
                                str(directory / "contacts.csv")]
    if neutral_frames:
        commands["measurements"].extend(["--rod-axes", str(artifacts / "segment_axes.json")])
    if record_geometry:
        commands["measurements"].extend(["--geometry-csv", str(directory / "geometry.csv")])
    commands["gazebo"] = [
        "ros2", "launch", "drone_sim", "rover_orbit.launch.py", "gui:=false", "tether:=true",
        f"tether_case:={case}", f"tether_links:={count}", f"heading_mode:={heading}",
        f"motion_mode:={mode}", f"csv_path:={motion_path}", f"uncapped:={str(uncapped).lower()}",
        f"neutral_frames:={str(neutral_frames).lower()}", f"world_artifacts:={artifacts}",
    ]
    try:
        for name, command in commands.items():
            path = stats_path if name == "stats" else directory / f"{name}.log"
            with path.open("w") as log:
                processes.append(subprocess.Popen(
                    command, stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True, env=env,
                ))
        start = time.monotonic()
        while True:
            launch_exit = processes[-1].poll()
            if launch_exit is not None:
                reason = f"Launch exited with {launch_exit} before test completion."
                break
            if finished(motion_path, mode):
                time.sleep(0.7)
                done = True
                break
            if time.monotonic() - start > timeout:
                reason = f"Timed out after {timeout:g} wall seconds."
                break
            time.sleep(0.25)
    finally:
        for process in reversed(processes):
            stop(process)
    motion = rows(motion_path)
    stats = read_stats(stats_path)
    log = ANSI.sub("", (directory / "gazebo.log").read_text(errors="replace"))
    assertion = next((line.strip() for line in log.splitlines()
                      if "Assertion" in line and ("dart" in line.lower() or "dynamics/" in line)),
                     None)
    dart_abort = assertion is not None
    if not dart_abort:
        dart_abort = bool(re.search(r"(Aborted|exit code -6\b|exit code 134\b)", log)
                          and re.search(r"libdart|dartsim", log))
    measure = rows(measurements_path)
    measurement_summary = {}
    if measure:
        for end in ("anchor", "rover"):
            for axis in ("az", "el"):
                key = f"{end}_{axis}_error_deg"
                column = f"{end}_error_deg" if axis == "az" else f"{end}_el_link_error_deg"
                errors = [float(r[column]) for r in measure if math.isfinite(float(r[column]))]
                if errors:
                    measurement_summary[f"{key}_rms"] = math.sqrt(
                        statistics.mean(error * error for error in errors)
                    )
    result = {
        "scenario": scenario, "links": count, "status": "complete" if done and not dart_abort else (
            "dart_abort" if dart_abort else "incomplete"),
        "dart_abort": dart_abort, "dart_assertion": assertion, "reason": reason,
        "motion_samples": len(motion), "angle_samples": len(measure),
        "length_m": TETHER_CASES[case][1] * LINK_LENGTH_M,
        "uncapped": uncapped,
        "neutral_frames": neutral_frames,
        "record_geometry": record_geometry,
        **measurement_summary,
        **rtf_metrics(stats, motion),
    }
    if motion:
        result.update(progress_deg=float(motion[-1]["progress_deg"]),
                      radial_visit=int(motion[-1]["radial_visit"] or 0),
                      max_abs_radius_error_m=max(abs(float(r["radius_error_m"])) for r in motion),
                      max_abs_heading_error_deg=max(abs(float(r["yaw_error_deg"])) for r in motion),
                      last_motion_sim_s=int(motion[-1]["sim_time_ns"]) / 1e9)
    if (directory / "contacts.csv").is_file():
        result["contact_rows"] = len(rows(directory / "contacts.csv"))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--links", nargs="+", type=int, default=[30, 60, 90])
    parser.add_argument("--cases", nargs="+", choices=SCENARIOS, default=list(SCENARIOS))
    parser.add_argument("--timeout", type=float, default=450)
    parser.add_argument("--domain", default="81")
    parser.add_argument("--capped", action="store_true")
    parser.add_argument("--neutral-frames", action="store_true")
    parser.add_argument("--record-geometry", action="store_true")
    parser.add_argument("--resume", action="store_true",
                        help="Keep completed records and run only the requested missing cases.")
    args = parser.parse_args()
    if (not math.isfinite(args.timeout) or args.timeout <= 0
            or len(set(args.links)) != len(args.links)
            or not all(3 <= count <= 96 for count in args.links)
            or len(set(args.cases)) != len(args.cases)):
        parser.error("provide distinct cases, distinct link counts between 3 and 96, and a timeout")
    args.output.mkdir(parents=True, exist_ok=args.resume)
    summary_path = args.output / "summary.json"
    records = json.loads(summary_path.read_text()) if summary_path.is_file() else []
    by_case = {(record["links"], record["scenario"]): record for record in records}
    if any(record.get("neutral_frames") != args.neutral_frames
           or record.get("record_geometry", False) != args.record_geometry
           or record["uncapped"] != (not args.capped) for record in records):
        parser.error("resume requires the original frame and pacing options")
    for count in args.links:
        for scenario in args.cases:
            if (count, scenario) in by_case:
                continue
            path = (args.output / f"n{count:02d}_{scenario}").resolve()
            if path.exists():
                path.rename(path.with_name(path.name + "_partial_" + uuid.uuid4().hex[:8]))
            result = run(path, scenario, count, timeout=args.timeout, domain=args.domain,
                         uncapped=not args.capped, neutral_frames=args.neutral_frames,
                         record_geometry=args.record_geometry)
            records.append(result)
            (path / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
            temporary = summary_path.with_suffix(".tmp")
            temporary.write_text(json.dumps(records, indent=2) + "\n")
            temporary.replace(summary_path)
            print(json.dumps(result), flush=True)
    return int(any(r["status"] != "complete" for r in records))


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130) from None
