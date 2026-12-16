"""Rigid transforms and local cable directions for the virtual angle sensor."""

import math
from dataclasses import dataclass


IDENTITY = (0.0, 0.0, 0.0, 1.0)
ZERO = (0.0, 0.0, 0.0)
BASIS = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def normalize(values, tolerance=1e-10):
    length = math.hypot(*values)
    if not math.isfinite(length) or length <= tolerance:
        raise ValueError("Degenerate or non-finite vector")
    return tuple(value / length for value in values)


def add_scaled(origin, direction, scale=1.0):
    return tuple(a + scale * b for a, b in zip(origin, direction))


def multiply(first, second):
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def conjugate(rotation):
    x, y, z, w = rotation
    return (-x, -y, -z, w)


def rotate(rotation, vector):
    return multiply(multiply(rotation, (*vector, 0.0)), conjugate(rotation))[:3]


def mount_rotation(rpy_deg):
    axes = [
        (*[value * math.sin(math.radians(angle) / 2) for value in axis],
         math.cos(math.radians(angle) / 2))
        for axis, angle in zip(BASIS, rpy_deg)
    ]
    return normalize(multiply(axes[2], multiply(axes[1], axes[0])))


@dataclass(frozen=True)
class Pose:
    position: tuple = ZERO
    rotation: tuple = IDENTITY

    def compose(self, relative):
        return Pose(
            add_scaled(self.position, rotate(self.rotation, relative.position)),
            normalize(multiply(self.rotation, relative.rotation)),
        )


def angles_deg(unit_direction):
    """Return azimuth and positive-down elevation; vertical azimuth is undefined."""
    x, y, z = unit_direction
    horizontal = math.hypot(x, y)
    azimuth = math.degrees(math.atan2(y, x)) if horizontal > 1e-6 else math.nan
    return azimuth, math.degrees(math.atan2(-z, horizontal))


def measure_direction(sensor_pose, start_world, end_world):
    direction_world = normalize(add_scaled(end_world, start_world, -1.0))
    direction_local = rotate(conjugate(sensor_pose.rotation), direction_world)
    return direction_world, direction_local
