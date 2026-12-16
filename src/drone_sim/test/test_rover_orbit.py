"""Check fixed- and tangent-heading orbit commands at known locations."""

import math

import pytest

from drone_sim.rover_orbit import (
    ELLIPSE_DURATION_S, ellipse_reference, ellipse_velocity, orbit_velocity, wrap,
)


@pytest.mark.parametrize(("x", "y", "vx", "vy"), (
    (2.3, 0.0, 0.0, 0.25),
    (0.0, 2.3, -0.25, 0.0),
    (-2.3, 0.0, 0.0, -0.25),
    (0.0, -2.3, 0.25, 0.0),
))
def test_cardinal_commands_keep_world_heading(x, y, vx, vy):
    assert orbit_velocity(x, y, 0.0, 2.3, 0.25) == pytest.approx((vx, vy, 0.0))


def test_transform_and_heading_correction():
    assert orbit_velocity(2.3, 0, math.pi / 2, 2.3, 0.25) == pytest.approx(
        (0.25, 0.0, -0.5),
    )


def test_correct_inward_when_outside_orbit():
    assert orbit_velocity(2.4, 0, 0, 2.3, 0.25) == pytest.approx((-0.2, 0.25, 0.0))


def test_progress_across_bearing_wrap():
    assert math.degrees(wrap(math.radians(-179 - 179))) == pytest.approx(2.0)


@pytest.mark.parametrize(("x", "y", "heading"), (
    (2.3, 0, 90), (0, 2.3, 180), (-2.3, 0, -90), (0, -2.3, 0),
))
def test_tangent_mode_drives_forward_with_yaw_feedforward(x, y, heading):
    assert orbit_velocity(x, y, math.radians(heading), 2.3, 0.15, "tangent") == pytest.approx(
        (0.15, 0.0, 0.15 / 2.3),
    )


def test_ellipse_closes_with_zero_feedforward_twist():
    start = ellipse_reference(0, 2.30)
    end = ellipse_reference(ELLIPSE_DURATION_S, 2.30)
    assert end[0] - start[0] == pytest.approx(math.tau)
    assert end[1:] == pytest.approx(start[1:])
    assert end[4:] == pytest.approx((0, 0, 0))


def test_ellipse_heading_is_independent_of_the_path_tangent():
    quarter = ellipse_reference(21, 2.30)
    _, x, y, yaw, vx, vy, yaw_rate = quarter
    assert (x, y, yaw) == pytest.approx((0, 1.95, math.pi / 3))
    assert vx < 0
    assert (vy, yaw_rate) == pytest.approx((0, 0))
    body_x, body_y, turn = ellipse_velocity(x, y, yaw, quarter, 0.24)
    assert (body_x, body_y, turn) == pytest.approx((vx / 2, -vx * math.sqrt(3) / 2, 0))


def test_ellipse_limits_total_translation_speed():
    ref = ellipse_reference(21, 2.30)
    vx, vy, yaw_rate = ellipse_velocity(1, 1, 0, ref, 0.24)
    assert math.hypot(vx, vy) == pytest.approx(0.24)
    assert yaw_rate == 0.5
