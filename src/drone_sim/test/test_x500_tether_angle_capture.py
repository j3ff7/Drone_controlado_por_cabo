"""Verify terminal signs and frame transformations in the X500 flight recorder."""

import csv
import json
import math
from pathlib import Path
import sys

from geometry_msgs.msg import Transform, Vector3
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from check_x500_tether_angles import (  # noqa: E402
    FIELDS, MODEL, WRENCH_FIELDS, circular_mean, join_wrenches, measurement,
    orbit_metrics, summarize, summarize_phases,
)


def transform(xyz=(0.0, 0.0, 0.0), yaw_deg=0.0):
    """Make a rotation about +Z and a translation."""
    pose = Transform()
    pose.translation = Vector3(x=xyz[0], y=xyz[1], z=xyz[2])
    pose.rotation.z = math.sin(math.radians(yaw_deg) / 2)
    pose.rotation.w = math.cos(math.radians(yaw_deg) / 2)
    return pose


def test_reference_respects_local_frames_and_terminal_sign():
    """An aligned terminal is seen differently by the two sensor frames."""
    poses = {
        MODEL: transform(yaw_deg=90.0),
        **{f"segment_{i}": transform() for i in range(1, 10)},
        "segment_10": transform(yaw_deg=90.0),
        "tether_tip": transform((0.0, -2.0, 0.0)),
    }
    mounts = {"drone": transform(yaw_deg=90.0), "anchor": transform((2.0, 0.0, 0.0))}
    data = measurement(poses, mounts, {"drone": (0.0, 0.0), "anchor": (0.0, 0.0)})
    row = dict(zip(FIELDS[2:], data))
    assert row["yaw_deg"] == pytest.approx(90.0)
    assert row["anchor_gap_m"] == pytest.approx(0.0)
    assert row["drone_vector_error_deg"] == pytest.approx(0.0)
    assert row["anchor_vector_error_deg"] == pytest.approx(0.0)


@pytest.mark.parametrize("height,stable", [(0.0, False), (0.75, True)])
def test_hover_requires_flight(height, stable):
    """A five-second window on the ground is not hover."""
    row = {field: 0.0 for field in FIELDS}
    rows = [dict(row, sim_s=0.1 * i, z_m=height if i >= 20 else 0.0) for i in range(71)]
    result = summarize(rows, hover_start=2.0)
    assert result["requested_hover_window"]["stable_at_20cm_or_higher"] is stable
    assert bool(result["airborne"]["samples"]) is stable


def test_lateral_summary_wraps_azimuth_and_uses_only_named_windows():
    """Window by the Gazebo timestamp, not arrival order or wall time."""
    row = {field: 0.0 for field in FIELDS}
    stamps = (1_000_000_000, 2_000_000_000, 2_020_000_000, 4_000_000_000)
    azimuths = (0, 179, -179, 45)
    rows = [dict(row, sim_time_ns=t, anchor_az_deg=az) for t, az in zip(stamps, azimuths)]
    phases = [{"name": "positive_y", "start_ns": stamps[1], "end_ns": stamps[2],
               "target_world_m": [0.0, 0.0, 0.0]}]
    captured, = summarize_phases(rows, {"phases": phases})
    assert captured["samples"] == 2
    assert captured["full_window_captured"]
    assert abs(captured["anchor"]["az_deg"]) == pytest.approx(180.0)
    assert circular_mean([math.nan]) is None


def test_axial_wrench_uses_terminal_child_frames_and_rejects_stale_poses(tmp_path):
    """Resolve anchor projection and polarity with the terminal rotated to +Y."""
    for sensor in ("drone", "anchor"):
        with (tmp_path / f"{sensor}_wrench.csv").open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(WRENCH_FIELDS)
            writer.writerow((1_001_000_000, 2.0, -3.0, 0.0, math.hypot(2.0, 3.0)))
            writer.writerow((1_050_000_000, 2.0, -3.0, 0.0, math.hypot(2.0, 3.0)))
    result = join_wrenches(tmp_path, [{
        "sim_time_ns": 1_000_000_000, "tip_axis_x": 0.0, "tip_axis_y": 1.0, "tip_axis_z": 0.0,
    }])
    assert result["drone"]["matched_samples"] == result["anchor"]["matched_samples"] == 1
    assert result["drone"]["samples"][0]["axial_n"] == 2.0
    assert result["anchor"]["samples"][0]["axial_n"] == 3.0
    (tmp_path / "segment_axes.json").write_text(json.dumps({"segment_1": [0, 1, 0]}))
    calibrated = join_wrenches(tmp_path, [{
        "sim_time_ns": 1_000_000_000, "tip_axis_x": 0.0, "tip_axis_y": 1.0, "tip_axis_z": 0.0,
    }])
    assert calibrated["drone"]["samples"][0]["axial_n"] == -3.0


def test_neutral_frame_uses_physical_rod_direction():
    """The rod can point along Y even when its link frame starts unrotated."""
    poses = {
        MODEL: transform(),
        "segment_1": transform(),
        "segment_2": transform(),
        "tether_tip": transform((0.0, 2.0, 0.0)),
    }
    mounts = {"drone": transform(), "anchor": transform((0.0, 2.0, 0.0))}
    values = measurement(poses, mounts, {"drone": (90.0, 0.0), "anchor": (-90.0, 0.0)},
                         {"segment_1": [0, 1, 0], "segment_2": [0, 1, 0]})
    row = dict(zip(FIELDS[2:], values))
    assert row["drone_vector_error_deg"] == pytest.approx(0.0)
    assert row["anchor_vector_error_deg"] == pytest.approx(0.0)


@pytest.mark.parametrize("direction", [1, -1])
def test_orbit_metrics_count_actual_signed_turns(direction):
    """Crossing the branch cut does not change the observed direction."""
    phase = {"anchor_world_m": [1.7, 0.1, 0.15], "radius_reference_m": 1,
             "altitude_reference_m": 0.8, "direction": direction, "reference_completed": True}
    rows = [
        {"x_m": 1.7 + math.cos(i * math.tau * direction / 24),
         "y_m": 0.1 + math.sin(i * math.tau * direction / 24), "z_m": 0.8}
        for i in range(25)
    ]
    metrics = orbit_metrics(rows, phase)
    assert metrics["completed_orbit"]
    assert metrics["signed_turns"] == pytest.approx(direction)
    assert metrics["radius_error_rms_m"] == pytest.approx(0)
    assert not orbit_metrics(rows[:-1], phase)["completed_orbit"]
    assert not orbit_metrics(rows[:19], phase)["completed_orbit"]
