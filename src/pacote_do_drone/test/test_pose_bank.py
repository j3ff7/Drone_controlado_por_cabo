"""Unit tests for pose validation and reproducible bank generation."""

import json

from pacote_do_drone.catenary import catenary_configuration
from pacote_do_drone.pose_bank import (
    generate_pose_bank,
    load_and_check_bank,
    select_diverse,
    validate_candidate,
)


WORKSPACE = {
    "x": (-0.12, 0.4),
    "y": (-0.35, 0.35),
    "z": (1.65, 2.05),
}


def test_baseline_pose_passes_candidate_checks():
    configuration = catenary_configuration(scenario_id="baseline_5")
    configuration["joint_limit_deg"] = 30.0
    pose, reason = validate_candidate(
        (-0.1, 0.0, 1.65),
        configuration=configuration,
        max_tension_n=100.0,
        workspace_bounds=WORKSPACE,
    )
    assert reason is None
    assert pose["slack_m"] >= 0.15
    assert pose["theoretical_anchor_tension_N"] < 100.0


def test_candidate_outside_workspace_is_rejected():
    configuration = catenary_configuration(scenario_id="baseline_5")
    pose, reason = validate_candidate(
        (10.0, 0.0, 1.65),
        configuration=configuration,
        max_tension_n=100.0,
        workspace_bounds=WORKSPACE,
    )
    assert pose is None
    assert reason == "outside_workspace_x"


def test_selection_is_seeded_and_unique():
    candidates = [
        {
            "pose_id": f"P{index:04d}",
            "drone_attachment_world_m": [index / 10.0, 0.0, 1.0 + index / 20.0],
            "slack_m": index / 10.0,
            "horizontal_distance_m": index / 5.0,
            "theoretical_endpoint_slope_deg": index,
            "theoretical_anchor_tension_N": 1.0 + index / 10.0,
        }
        for index in range(1, 12)
    ]
    first = select_diverse(candidates, 5, seed=17)
    second = select_diverse(candidates, 5, seed=17)
    assert [pose["pose_id"] for pose in first] == [
        pose["pose_id"] for pose in second
    ]
    assert len({pose["pose_id"] for pose in first}) == 5


def test_pose_bank_generation_is_reproducible():
    arguments = {
        "count": 5,
        "generation_seed": 2026,
        "workspace_bounds": WORKSPACE,
        "max_tension_n": 100.0,
        "max_attempts": 1000,
    }
    first = generate_pose_bank(**arguments)
    second = generate_pose_bank(**arguments)
    assert [pose["drone_attachment_world_m"] for pose in first["poses"]] == [
        pose["drone_attachment_world_m"] for pose in second["poses"]
    ]


def test_generated_bank_passes_staleness_and_pose_checks(tmp_path):
    bank = generate_pose_bank(
        count=5,
        generation_seed=81,
        workspace_bounds=WORKSPACE,
        max_tension_n=100.0,
        max_attempts=1000,
    )
    path = tmp_path / "bank.json"
    path.write_text(json.dumps(bank), encoding="utf-8")
    loaded = load_and_check_bank(path)
    assert loaded["valid_count"] == 5


def test_analyzer_discovers_three_digit_pose_files(tmp_path):
    from pacote_do_drone.validate_catenary import mission_pose_files

    (tmp_path / "pose_01.csv").touch()
    (tmp_path / "pose_100.csv").touch()
    (tmp_path / "pose_100_visit_02.csv").touch()
    poses = mission_pose_files(tmp_path)
    assert [(pose, path.name) for pose, path in poses] == [
        (1, "pose_01.csv"),
        (100, "pose_100.csv"),
        (100, "pose_100_visit_02.csv"),
    ]
