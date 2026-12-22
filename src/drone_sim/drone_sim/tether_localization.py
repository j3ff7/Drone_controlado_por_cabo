"""Relative endpoint localization from tether directions and deployed length."""

import math

from drone_sim.tether_angle_geometry import normalize


def estimate_trigonometric(length, drone_inward):
    """Apply Eq. (4.1) to the outward world direction, opposite the drone sensor."""
    if not math.isfinite(length) or length <= 0:
        raise ValueError("Cable length must be positive and finite.")
    return tuple(-length * value for value in normalize(drone_inward))


def estimate_catenary(length, anchor_inward, drone_inward):
    """Integrate Eqs. (4.2)-(4.5) over an arc of the measured length."""
    if not math.isfinite(length) or length <= 0:
        raise ValueError("Cable length must be positive and finite.")
    ax, ay, az = normalize(anchor_inward)
    dx, dy, dz = normalize(drone_inward)
    horizontal_anchor, horizontal_drone = math.hypot(ax, ay), math.hypot(dx, dy)
    if min(horizontal_anchor, horizontal_drone) < 1e-6:
        raise ValueError("A vertical tangent does not resolve the catenary plane.")
    m0, m1 = az / horizontal_anchor, -dz / horizontal_drone
    if m1 - m0 < 1e-8:
        raise ValueError("The two slopes do not define a finite hanging catenary.")
    u0, u1 = math.asinh(m0), math.asinh(m1)
    scale = length / (m1 - m0)
    radius = scale * (u1 - u0)
    # Rationalized difference of coshes; exact even with equal endpoint elevations.
    height = length * (m1 + m0) / (math.hypot(1.0, m1) + math.hypot(1.0, m0))
    return (radius * ax / horizontal_anchor, radius * ay / horizontal_anchor, height), scale


def ideal_end_directions(length, displacement):
    """Forward reference: inward unit tangents of a free catenary between known points."""
    dx, dy, dz = displacement
    horizontal = math.hypot(dx, dy)
    if (not math.isfinite(length) or not all(map(math.isfinite, displacement))
            or horizontal < 1e-8 or math.hypot(horizontal, dz) >= length):
        raise ValueError("The reference needs nonvertical endpoints and positive slack.")
    projected_arc = math.sqrt((length - abs(dz)) * (length + abs(dz)))
    target = projected_arc / horizontal
    # Solve sinh(u)/u = sqrt(L^2 - dz^2)/horizontal, u = horizontal/(2*lambda).
    lo, hi = 0.0, 1.0
    while math.sinh(hi) / hi < target:
        hi *= 2
    for _ in range(60):
        half = (lo + hi) / 2
        if math.sinh(half) / half < target:
            lo = half
        else:
            hi = half
    half = (lo + hi) / 2
    shift = math.asinh(dz / projected_arc)
    ex, ey = dx / horizontal, dy / horizontal
    return (normalize((ex, ey, math.sinh(shift - half))),
            normalize((-ex, -ey, -math.sinh(shift + half))))
