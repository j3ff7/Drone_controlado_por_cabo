"""Test tether directions independently of Gazebo and the ROS graph."""

import math

import pytest

from drone_sim.tether_angle_geometry import Pose, angles_deg, measure_direction, mount_rotation


def test_local_yaw_changes_without_changing_world_direction():
    start = (4.0, 0.0, 3.0)
    end = (5.0, 0.0, 2.0)
    level = Pose(start)
    yawed = Pose(start, mount_rotation((0.0, 0.0, 90.0)))
    world, level_direction = measure_direction(level, start, end)
    rotated_world, local = measure_direction(yawed, start, end)
    assert rotated_world == world
    assert angles_deg(level_direction) == pytest.approx((0.0, 45.0))
    assert angles_deg(local) == pytest.approx((-90.0, 45.0))


@pytest.mark.parametrize("rpy", [(10.0, 0.0, 0.0), (0.0, 10.0, 0.0)])
def test_vertical_cable_with_tilted_mount(rpy):
    start, end = (0.0, 0.0, 1.0), (0.0, 0.0, 0.0)
    world, local = measure_direction(Pose(start), start, end)
    azimuth, elevation = angles_deg(local)
    assert math.isnan(azimuth)
    assert elevation == pytest.approx(90.0)
    rotated_world, tilted = measure_direction(
        Pose(start, mount_rotation(rpy)), start, end,
    )
    assert rotated_world == world
    assert angles_deg(tilted)[1] == pytest.approx(80.0)


def test_opposite_end_reports_local_span_not_endpoint_chord():
    near_drone = ((0.0, 0.0, 2.0), (1.0, 0.0, 1.0))
    near_anchor = ((3.0, 0.0, 0.0), (2.0, 0.0, 0.0))
    assert angles_deg(measure_direction(Pose(), *near_drone)[1]) == pytest.approx(
        (0.0, 45.0),
    )
    assert angles_deg(measure_direction(Pose(), *near_anchor)[1]) == pytest.approx(
        (180.0, 0.0),
    )


def test_pose_and_mount_offsets_are_composed():
    parent = Pose((2.0, 1.0, 0.0), mount_rotation((0.0, 0.0, 90.0)))
    mount = parent.compose(Pose((1.0, 0.0, 0.0), mount_rotation((0.0, 0.0, 90.0))))
    assert mount.position == pytest.approx((2.0, 2.0, 0.0))
    _, direction = measure_direction(mount, mount.position, (1.0, 2.0, 0.0))
    assert angles_deg(direction) == pytest.approx((0.0, 0.0))


def test_zero_length_span_is_not_a_measurement():
    with pytest.raises(ValueError, match="Degenerate"):
        measure_direction(Pose(), (1.0, 0.0, 0.0), (1.0, 0.0, 0.0))
