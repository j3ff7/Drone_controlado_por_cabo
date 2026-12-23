"""Repeat the two-lap X500 simulation serially and retain Gazebo/PX4 evidence."""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import uuid

from record_rover_experiment import stop
from rover_link_benchmark import ANSI, read_stats, rtf_metrics
from fly_x500_localization_orbit import orbit_altitude


SCRIPTS = Path(__file__).resolve().parent
PROJECT = SCRIPTS.parents[2]


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def run(directory, links, domain, neutral, flight_script="fly_x500_tether_orbit.py",
        altitude=None, anchor_diagnostics=False, tip_limit=None, tip_type=None,
        record_geometry=False):
    directory.mkdir()
    capture = directory / "capture"
    processes = []
    runtime = None
    reason = None
    env = dict(os.environ, ROS_DOMAIN_ID=domain, GZ_PARTITION=f"x500_{uuid.uuid4().hex}",
               ROS_LOG_DIR=str(directory / "ros_logs"))
    default_px4 = next((path for path in (PROJECT / "px4/PX4-Autopilot",
                                        PROJECT / "PX4-Autopilot", Path.home() / "PX4-Autopilot")
                        if path.is_dir()), PROJECT / "px4/PX4-Autopilot")
    px4 = Path(os.environ.get("PX4_AUTOPILOT_DIR", default_px4))
    px4_bin = px4.expanduser().resolve() / "build/px4_sitl_default/bin"

    def start(name, *command):
        with (directory / name).open("w") as log:
            process = subprocess.Popen(command, cwd=PROJECT, env=env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process

    def wait_until(check, deadline, launch):
        while time.monotonic() < deadline and launch.poll() is None:
            if check():
                return True
            time.sleep(0.2)
        return False

    launch_log = directory / "launch.log"
    stats_path = directory / "stats.jsonl"
    ready = False
    try:
        start("stats.jsonl", "gz", "topic", "--force-version", "12", "-e", "--json-output",
              "-t", "/world/default/stats")
        if anchor_diagnostics:
            for name, topic in (
                ("post_contacts.jsonl",
                 "/world/default/model/catenary_post/link/base_link/sensor/post_contacts/contact"),
                ("joint_state.jsonl", "/world/default/model/x500_tethered/joint_state"),
            ):
                start(name, "stdbuf", "-oL", "gz", "topic", "--force-version", "12",
                      "-e", "--json-output", "-t", topic)
        recorder = start("capture.log", sys.executable,
                         str(SCRIPTS / "check_x500_tether_angles.py"), str(capture),
                         "--duration", "250",
                         *(["--geometry-csv", str(capture / "geometry.csv")]
                           if record_geometry else []))
        launch = start("launch.log", "ros2", "launch", "drone_sim", "start_post.launch.py",
                       "gui:=false", "post_collision:=true", f"tether_links:={links}",
                       f"neutral_frames:={str(neutral).lower()}",
                       f"post_contact_sensor:={str(anchor_diagnostics).lower()}",
                       *([f"tip_joint_limit_deg:={tip_limit}"] if tip_limit is not None else []),
                       *([f"tip_joint_type:={tip_type}"] if tip_type else []))

        def locate_runtime():
            nonlocal runtime
            match = re.search(r"Scenario: (.+?) \| ROS", launch_log.read_text(errors="replace"))
            if match:
                runtime = Path(match[1])
            return runtime is not None

        if not wait_until(locate_runtime, time.monotonic() + 35, launch):
            raise RuntimeError("No runtime directory before shutdown/timeout.")
        if neutral:
            if not wait_until(lambda: capture.is_dir(), time.monotonic() + 10, launch):
                raise RuntimeError("Recorder output missing; cannot calibrate neutral frames.")
            shutil.copy2(runtime / "segment_axes.json", capture / "segment_axes.json")
        startup = runtime / "startup.log"
        ready = wait_until(lambda: startup.is_file() and "Ready for takeoff" in
                           startup.read_text(errors="replace"), time.monotonic() + 80, launch)
        if not ready:
            raise RuntimeError("PX4 did not reach Ready for takeoff.")
        if not wait_until(lambda: (capture / "measurements.csv").is_file() and
                          (capture / "measurements.csv").stat().st_size > 900,
                          time.monotonic() + 15, launch):
            raise RuntimeError("No synchronized sensor data before takeoff.")
        flight = start("flight.log", sys.executable,
                       str(SCRIPTS / flight_script), str(capture / "phases.json"),
                       *(["--altitude", str(altitude)] if altitude is not None else []))
        time.sleep(0.8)
        with (directory / "takeoff.log").open("w") as log:
            for command in (("px4-param", "set", "MIS_TAKEOFF_ALT", "1.85"),
                            ("px4-commander", "takeoff")):
                subprocess.run([str(px4_bin / command[0]), *command[1:]], cwd=runtime, env=env,
                               stdout=log, stderr=subprocess.STDOUT, check=True, timeout=15)
        if not wait_until(lambda: flight.poll() is not None, time.monotonic() + 650, launch):
            raise RuntimeError("Orbit interrupted by shutdown or timeout.")
        if flight.returncode:
            message = read_json(capture / "phases.json").get("failure")
            raise RuntimeError(message or f"Flight exited with {flight.returncode}; see flight.log.")
        time.sleep(1)
        if recorder.poll() is None:
            # The vehicle is on the ground. Let the recorder flush its partial-duration CSV.
            os.killpg(recorder.pid, signal.SIGINT)
            recorder.wait(timeout=15)
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        reason = str(error)
    finally:
        for process in reversed(processes):
            stop(process)

    startup = runtime / "startup.log" if runtime else None
    if startup and startup.is_file():
        shutil.copy2(startup, directory / "gazebo_px4.log")
    raw = ANSI.sub("", (directory / "gazebo_px4.log").read_text(errors="replace")
                   if (directory / "gazebo_px4.log").is_file() else
                   launch_log.read_text(errors="replace"))
    assertion = next((line.strip() for line in raw.splitlines()
                      if "Assertion" in line and "dart" in line.lower()), None)
    dart_abort = bool(assertion or (re.search(r"Aborted|exit code -6\b|status 134", raw)
                                   and re.search(r"libdart|dartsim", raw)))
    measurements = capture / "measurements.csv"
    if measurements.is_file() and measurements.stat().st_size > 900:
        with (directory / "analysis.log").open("w") as log:
            subprocess.run([sys.executable, str(SCRIPTS / "check_x500_tether_angles.py"),
                            str(capture), "--summarize-only"], stdout=log, stderr=subprocess.STDOUT)
    summary = read_json(capture / "summary.json")
    mission = summary.get("orbit_flight", summary.get("lateral_flight",
                          read_json(capture / "phases.json")))
    stats = read_stats(stats_path)
    phase_metrics = []
    for phase in mission.get("phases", []):
        bounds = [{"sim_time_ns": phase[key]} for key in ("start_ns", "end_ns")]
        metrics = rtf_metrics(stats, bounds)
        phase_metrics.append({**phase, "rtf": metrics.get("rtf_motion")})
    mission["phases"] = phase_metrics
    expect_laps = flight_script != "fly_x500_tether_hover.py"
    phase_count = 2 if flight_script == "fly_x500_tether_orbit.py" else 1
    completed = (mission.get("mission_completed") and mission.get("disarmed_after_landing")
                 and len(phase_metrics) == phase_count
                 and all(p.get("full_window_captured")
                         and (not expect_laps or p.get("completed_orbit")) for p in phase_metrics))
    failsafe = None
    final_px4_state = None
    if runtime:
        try:
            from pyulog import ULog
            logs = sorted(runtime.glob("log/*/*.ulg"))
            if logs:
                status = ULog(str(logs[-1]), ["vehicle_status"]).get_dataset("vehicle_status").data
                failsafe = bool(any(status["failsafe"]))
                final_px4_state = {key: int(status[key][-1])
                                   for key in ("nav_state", "arming_state", "failsafe")}
        except (ImportError, OSError, KeyError, ValueError, IndexError):
            pass
    return {"links": links, "neutral_frames": neutral, "runtime": str(runtime),
            "record_geometry": record_geometry,
            "anchor_diagnostics": anchor_diagnostics, "tip_joint_limit_override_deg": tip_limit,
            "tip_joint_type_override": tip_type,
            "status": ("dart_abort" if dart_abort else
                       "complete" if completed and not reason else "incomplete"),
            "reason": reason, "dart_abort": dart_abort, "dart_assertion": assertion,
            "px4_ready": ready,
            "failsafe": failsafe, "final_px4_state": final_px4_state,
            "orbit": mission, **rtf_metrics(stats, []),
            "peak_height_gain_m": summary.get("peak_height_gain_m"),
            "samples": summary.get("samples", 0)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--links", nargs="+", type=int, default=[30, 60, 90])
    parser.add_argument("--original-frames", action="store_true")
    parser.add_argument("--record-geometry", action="store_true")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--hover-localization", action="store_true",
                      help="Fly one fixed waypoint instead of the orbital experiment.")
    mode.add_argument("--orbit-localization", action="store_true",
                      help="Fly one constant-height lap for localization assessment.")
    parser.add_argument("--domain", default="82")
    parser.add_argument("--altitude", type=orbit_altitude,
                        help="Override the world Z of --orbit-localization.")
    parser.add_argument("--anchor-diagnostics", action="store_true",
                        help="Record native Gazebo post contacts and tether joint states.")
    parser.add_argument("--tip-joint-limit", type=float,
                        help="Override the symmetric terminal joint limits in degrees.")
    parser.add_argument("--tip-joint-type", choices=("universal", "ball"),
                        help="Terminal joint type; the post launch defaults to ball. --tip-joint-limit implies universal.")
    args = parser.parse_args()
    if args.altitude is not None and not args.orbit_localization:
        parser.error("--altitude requires --orbit-localization")
    if args.tip_joint_limit is not None and not 0 < args.tip_joint_limit <= 85:
        parser.error("--tip-joint-limit must be in (0, 85]")
    if args.tip_joint_limit is not None and args.tip_joint_type == "ball":
        parser.error("--tip-joint-limit does not apply to a ball joint")
    if len(set(args.links)) != len(args.links) or not all(3 <= n <= 96 for n in args.links):
        parser.error("use distinct link counts between 3 and 96")
    args.output.mkdir(parents=True)
    summary_path = args.output / "summary.json"
    records = []
    for count in args.links:
        path = (args.output / f"n{count:02d}").resolve()
        script = ("fly_x500_tether_hover.py" if args.hover_localization else
                  "fly_x500_localization_orbit.py" if args.orbit_localization else
                  "fly_x500_tether_orbit.py")
        row = run(path, count, args.domain, not args.original_frames, script,
                  args.altitude, args.anchor_diagnostics, args.tip_joint_limit,
                  args.tip_joint_type, args.record_geometry)
        records.append(row)
        (path / "summary.json").write_text(json.dumps(row, indent=2) + "\n")
        temporary = summary_path.with_suffix(".tmp")
        temporary.write_text(json.dumps(records, indent=2) + "\n")
        temporary.replace(summary_path)
        print(f"N={count}: {row['status']}; {row['reason'] or 'no interruption'}", flush=True)
    return int(any(r["status"] != "complete" for r in records))


if __name__ == "__main__":
    raise SystemExit(main())
