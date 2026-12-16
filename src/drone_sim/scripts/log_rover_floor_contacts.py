"""Capture actual Gazebo segment/ground contacts in simulation time."""

import argparse
import csv
import json
from pathlib import Path
import re
import signal
import subprocess


SEGMENT = re.compile(r"(?:^|::)(segment_[0-9]+)::collision$")
FLOOR = "ground_plane::ground::plane"


def contact_rows(message):
    stamp = message.get("header", {}).get("stamp")
    if stamp is None:
        return
    time_ns = 10**9 * int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0))
    for contact in message.get("contact", []):
        names = [contact.get(key, {}).get("name", "") for key in ("collision1", "collision2")]
        for first, second in (names, names[::-1]):
            segment = SEGMENT.search(first)
            if segment and (second == FLOOR or second.endswith("::" + FLOOR)):
                yield time_ns, segment[1]
                break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    path = parser.parse_args().output
    path.parent.mkdir(parents=True, exist_ok=True)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    with path.open("w", newline="", buffering=1) as handle:
        writer = csv.writer(handle)
        writer.writerow(("sim_time_ns", "segment"))
        gazebo = subprocess.Popen(
            ["gz", "topic", "--force-version", "12", "-e", "--json-output",
             "-t", "/tether/segment_contacts"], stdout=subprocess.PIPE, text=True,
        )
        try:
            for line in gazebo.stdout:
                if line.strip():
                    writer.writerows(contact_rows(json.loads(line)))
            raise RuntimeError(f"Gazebo contact stream stopped: {gazebo.wait()}")
        except KeyboardInterrupt:
            pass
        finally:
            if gazebo.poll() is None:
                gazebo.terminate()
                try:
                    gazebo.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    gazebo.kill()
                    gazebo.wait()


if __name__ == "__main__":
    main()
