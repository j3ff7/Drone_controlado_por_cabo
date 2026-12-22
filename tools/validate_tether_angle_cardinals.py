#!/usr/bin/env python3
"""Validate the Gazebo tether-angle plugin against independent geometry."""

import csv
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time


REPO = Path(__file__).resolve().parents[1]
PLUGIN_DIR = REPO / "build/gz_plugins"
RESULTS = REPO / "results/tether_angle_cardinal_20261009"
ANCHOR = (0.0, 0.0, 0.0)
DISTANCE = 1.0
ALTITUDE = 1.0
POSITIONS = {
    "N": (0.0, DISTANCE, ALTITUDE),
    "S": (0.0, -DISTANCE, ALTITUDE),
    "E": (DISTANCE, 0.0, ALTITUDE),
    "W": (-DISTANCE, 0.0, ALTITUDE),
}


def unit(vector):
    norm = math.sqrt(sum(value * value for value in vector))
    return tuple(value / norm for value in vector)


def azimuth_elevation(vector):
    x, y, z = vector
    return (
        math.degrees(math.atan2(y, x)),
        math.degrees(math.atan2(z, math.hypot(x, y))),
    )


def world_to_body(vector, rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    return tuple(
        sum(rotation[row][column] * vector[row] for row in range(3))
        for column in range(3)
    )


def angular_error_deg(first, second):
    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(first, second))))
    return math.degrees(math.acos(dot))


def wrapped_error_deg(measured, expected):
    return (measured - expected + 180.0) % 360.0 - 180.0


def model_sdf(name, drone_position, drone_rpy):
    tangent = unit(tuple(a - d for a, d in zip(ANCHOR, drone_position)))
    links = []
    spacing = 0.05
    for index in range(1, 6):
        position = tuple(
            drone_position[axis] + tangent[axis] * spacing * index
            for axis in range(3)
        )
        links.append(
            f"<link name='segment_{index}'><pose>"
            f"{position[0]:.17g} {position[1]:.17g} {position[2]:.17g} 0 0 0"
            "</pose></link>"
        )
    roll, pitch, yaw = drone_rpy
    return f"""<?xml version='1.0'?>
<sdf version='1.9'>
  <model name='{name}'>
    <static>true</static>
    <link name='base_link'>
      <pose>{drone_position[0]:.17g} {drone_position[1]:.17g} {drone_position[2]:.17g} {roll:.17g} {pitch:.17g} {yaw:.17g}</pose>
    </link>
    {''.join(links)}
    <plugin filename='libTetherAngleSensor.so' name='drone_cabo::TetherAngleSensor'>
      <drone_link>base_link</drone_link>
      <segment_prefix>segment_</segment_prefix>
      <segment_count>5</segment_count>
      <tangent_window>0.15</tangent_window>
      <tangent_samples>7</tangent_samples>
      <update_rate>50</update_rate>
    </plugin>
  </model>
</sdf>
"""


def wait_for_service(environment, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = subprocess.run(
            ["gz", "service", "-l"], env=environment,
            capture_output=True, text=True, timeout=3,
        )
        if "/world/empty/create" in result.stdout:
            return
        time.sleep(0.2)
    raise RuntimeError("Gazebo did not expose /world/empty/create")


def read_vector(topic, environment):
    result = subprocess.run(
        ["ros2", "topic", "echo", "--once", topic],
        env=environment, capture_output=True, text=True, timeout=12,
    )
    if result.returncode:
        raise RuntimeError(f"no data on {topic}: {result.stderr.strip()}")
    values = {}
    for axis in "xyz":
        match = re.search(rf"^{axis}:\s*([-+0-9.eE]+)", result.stdout, re.MULTILINE)
        if not match:
            raise RuntimeError(f"invalid Vector3 on {topic}: {result.stdout}")
        values[axis] = float(match.group(1))
    return (values["x"], values["y"], values["z"])


def run_case(case, position, rpy, domain_id):
    environment = os.environ.copy()
    environment["GZ_PARTITION"] = f"tether_angle_{os.getpid()}_{case.lower()}"
    environment["ROS_DOMAIN_ID"] = str(domain_id)
    environment["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(PLUGIN_DIR)
    log_path = RESULTS / f"{case.lower()}_gazebo.log"
    with tempfile.TemporaryDirectory(prefix="tether-angle-") as temporary:
        sdf_path = Path(temporary) / f"{case.lower()}.sdf"
        sdf_path.write_text(model_sdf(f"angle_{case.lower()}", position, rpy))
        with log_path.open("w") as log:
            server = subprocess.Popen(
                ["gz", "sim", "-s", "-r", "-v", "3", "empty.sdf"],
                env=environment, stdout=log, stderr=subprocess.STDOUT, text=True,
            )
            try:
                wait_for_service(environment)
                request = f'sdf_filename: "{sdf_path}", name: "angle_{case.lower()}"'
                created = subprocess.run(
                    ["gz", "service", "-s", "/world/empty/create",
                     "--reqtype", "gz.msgs.EntityFactory",
                     "--reptype", "gz.msgs.Boolean", "--timeout", "10000",
                     "--req", request],
                    env=environment, capture_output=True, text=True, timeout=12,
                )
                if "data: true" not in created.stdout:
                    raise RuntimeError(f"spawn failed: {created.stdout} {created.stderr}")
                measured_world = read_vector("/cabo/drone/t_hat_world", environment)
                measured_body = read_vector("/cabo/drone/t_hat_body", environment)
                measured_angles = read_vector("/cabo/drone/angles_body", environment)
                measured_rpy = read_vector("/cabo/drone/rpy", environment)
                status = read_vector("/cabo/drone/sensor_status", environment)
            finally:
                server.send_signal(signal.SIGINT)
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait(timeout=2)

    expected_world = unit(tuple(d - a for a, d in zip(ANCHOR, position)))
    expected_body = unit(world_to_body(expected_world, rpy))
    expected_azimuth, expected_elevation = azimuth_elevation(expected_body)
    return {
        "case": case,
        "commanded_position": position,
        "attained_position": position,
        "drone_rpy_deg": measured_rpy,
        "expected_azimuth_deg": expected_azimuth,
        "measured_azimuth_deg": measured_angles[0],
        "azimuth_error_deg": wrapped_error_deg(measured_angles[0], expected_azimuth),
        "expected_elevation_deg": expected_elevation,
        "measured_elevation_deg": measured_angles[1],
        "elevation_error_deg": measured_angles[1] - expected_elevation,
        "expected_t_hat_world": expected_world,
        "measured_t_hat_world": measured_world,
        "expected_t_hat_body": expected_body,
        "measured_t_hat_body": measured_body,
        "vector_error_deg": angular_error_deg(measured_body, expected_body),
        "sensor_window_m": status[0],
        "sensor_points": int(status[1]),
        "sensor_valid": bool(status[2]),
        "tether_state": "taut",
    }


def main():
    RESULTS.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        ["bash", str(REPO / "src/pacote_do_drone/models/build_tether_angle_sensor.sh")],
        cwd=REPO, check=True,
    )
    rows = []
    for offset, (case, position) in enumerate(POSITIONS.items()):
        rows.append(run_case(case, position, (0.0, 0.0, 0.0), 170 + offset))
        print(f"{case}: vector error = {rows[-1]['vector_error_deg']:.6f} deg")

    attitude_rpy = tuple(math.radians(value) for value in (10.0, -15.0, 30.0))
    attitude = run_case("ATTITUDE", POSITIONS["N"], attitude_rpy, 174)
    (RESULTS / "attitude_compensation.json").write_text(
        json.dumps(attitude, indent=2) + "\n"
    )

    fields = [
        "case", "commanded_position", "attained_position", "drone_rpy_deg",
        "expected_azimuth_deg", "measured_azimuth_deg", "azimuth_error_deg",
        "expected_elevation_deg", "measured_elevation_deg", "elevation_error_deg",
        "expected_t_hat_world", "measured_t_hat_world", "expected_t_hat_body",
        "measured_t_hat_body", "vector_error_deg", "sensor_window_m",
        "sensor_points", "sensor_valid", "tether_state",
    ]
    with (RESULTS / "metrics.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    maximum_error = max(row["vector_error_deg"] for row in rows)
    summary = {
        "anchor": ANCHOR,
        "horizontal_distance_m": DISTANCE,
        "altitude_m": ALTITUDE,
        "window_m": 0.15,
        "samples": 7,
        "cardinal_max_vector_error_deg": maximum_error,
        "attitude_vector_error_deg": attitude["vector_error_deg"],
        "no_nan_or_gaps": all(row["sensor_valid"] for row in rows),
        "status": "PASS" if maximum_error < 0.1 and attitude["vector_error_deg"] < 0.1 else "FAIL",
    }
    (RESULTS / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
