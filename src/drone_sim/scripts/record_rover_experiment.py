"""Run one Gazebo rover experiment and capture its X11 window and CSV logs."""

import argparse
import csv
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time


def gazebo_windows():
    tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
    return {int(window, 16) for window in re.findall(r'(0x[0-9a-f]+) "Gazebo Sim"', tree)}


def stop(process, timeout=12):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


RADIAL_VISITS = {"near_taut": 3, "floor_contact": 9}


def finished(path, mode):
    if not path.is_file():
        return False
    with path.open() as handle:
        last = None
        for last in csv.DictReader(handle):
            pass
    if not last or None in last.values():
        return False
    try:
        if mode in RADIAL_VISITS:
            return int(last["radial_visit"]) == RADIAL_VISITS[mode] and float(last["radial_hold_s"]) >= 8
        return last["test_complete"] == "1"
    except (KeyError, ValueError):
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("mode", choices=["orbit", *RADIAL_VISITS, "ellipse"])
    parser.add_argument("--case", choices=["symmetric", "asymmetric", "unloaded"],
                        default="asymmetric")
    parser.add_argument("--heading", choices=["fixed", "tangent"], default="fixed")
    args = parser.parse_args()
    if args.mode != "orbit" and (args.case != "asymmetric" or args.heading != "fixed"):
        parser.error("Select the asymmetric tether and omit --heading for the numbered tests.")
    if not os.environ.get("DISPLAY"):
        parser.error("A visible X11 DISPLAY is required.")
    args.output.mkdir(parents=True, exist_ok=True)
    args.output = args.output.resolve()
    for name in ("experiment.mp4", "motion.csv", "measurements.csv", "contacts.csv"):
        if (args.output / name).exists():
            parser.error(f"Refusing to overwrite {args.output / name}.")
    script = Path(__file__).resolve().parent
    motion = args.output / "motion.csv"
    commands = []
    tether = args.case != "unloaded"
    if tether:
        commands.append(("measurements", [
            sys.executable, str(script / "check_rover_tether.py"),
            str(args.output / "measurements.csv"), "--tether-case", args.case,
            "--startup-timeout", "60", "--duration", "240",
        ]))
    if args.mode in ("floor_contact", "ellipse"):
        commands.append(("contacts", [
            sys.executable, str(script / "log_rover_floor_contacts.py"),
            str(args.output / "contacts.csv"),
        ]))
    launch = [
        "ros2", "launch", "drone_sim", "rover_orbit.launch.py",
        f"tether:={str(tether).lower()}", f"motion_mode:={args.mode}",
        f"heading_mode:={args.heading}", f"csv_path:={motion}",
        f"camera:={'side' if args.mode in RADIAL_VISITS else 'overview'}",
    ]
    if tether:
        launch.append(f"tether_case:={args.case}")
    processes = []
    capture = None
    seen = gazebo_windows()
    try:
        for name, command in [*commands, ("gazebo", launch)]:
            with (args.output / f"{name}.log").open("w") as log:
                process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                           start_new_session=True)
            processes.append(process)
        deadline = time.monotonic() + 30
        while not (windows := gazebo_windows() - seen):
            if time.monotonic() > deadline or processes[-1].poll() is not None:
                raise RuntimeError("Gazebo GUI did not open; inspect gazebo.log.")
            time.sleep(0.3)
        if len(windows) != 1:
            raise RuntimeError("More than one new Gazebo window opened on this display.")
        with (args.output / "ffmpeg.log").open("w") as log:
            capture = subprocess.Popen([
                "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "warning",
                "-f", "x11grab", "-framerate", "20", "-draw_mouse", "0",
                "-window_id", str(windows.pop()), "-i", os.environ["DISPLAY"],
                "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2",
                "-threads", "2", "-c:v", "libx264", "-preset", "ultrafast",
                "-crf", "23", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                str(args.output / "experiment.mp4"),
            ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic() + 600
        next_report = time.monotonic() + 30
        while not finished(motion, args.mode):
            if (time.monotonic() > deadline or capture.poll() is not None
                    or any(p.poll() is not None for p in processes)):
                raise RuntimeError("Run or recording did not complete; inspect the output logs.")
            if time.monotonic() >= next_report:
                print(f"Recording {args.output.name}...", flush=True)
                next_report += 30
            time.sleep(1)
        time.sleep(3)
        print(f"Completed and recorded: {args.output}")
    finally:
        if capture is not None:
            stop(capture)
        for process in processes:
            stop(process)


if __name__ == "__main__":
    main()
