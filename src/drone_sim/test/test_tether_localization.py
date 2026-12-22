"""Test localization against independently generated ideal geometry."""

import math

import pytest

from drone_sim.tether_localization import estimate_catenary, estimate_trigonometric
from drone_sim.tether_localization import ideal_end_directions


def test_trigonometric_recovers_taut_chord():
    """The sensor points back along the taut cable, not toward the drone."""
    assert estimate_trigonometric(5, (-3, 0, -4)) == pytest.approx((3, 0, 4))


@pytest.mark.parametrize("u0,u1", [(-0.5, 1.1), (0.23, 0.9), (-0.5, 0.5)])
def test_catenary_recovers_asymmetric_and_symmetric_endpoints(u0, u1):
    """Forward-evaluate z, arc length and directions, with a rotated catenary plane."""
    a = 1.2
    bearing = 0.8
    x, y = math.cos(bearing), math.sin(bearing)
    length = a * (math.sinh(u1) - math.sinh(u0))
    estimate, scale = estimate_catenary(length, (x, y, math.sinh(u0)),
                                        (-x, -y, -math.sinh(u1)))
    assert scale == pytest.approx(a)
    assert estimate == pytest.approx((a*(u1-u0)*x, a*(u1-u0)*y,
                                     a*(math.cosh(u1)-math.cosh(u0))))


def test_catenary_rejects_nonconvex_and_vertical_measurements():
    with pytest.raises(ValueError, match="slopes"):
        estimate_catenary(2.4, (1, 0, 1), (-1, 0, -1))
    with pytest.raises(ValueError, match="vertical"):
        estimate_catenary(2.4, (0, 0, 1), (-1, 0, -1))


@pytest.mark.parametrize("truth", [(-1.49, 0.25, 1.52), (1.9, -0.3, -0.2), (0.0, 1.7, 0.0)])
def test_forward_catenary_closes_inverse_model(truth):
    anchor, drone = ideal_end_directions(2.4, truth)
    estimate, _ = estimate_catenary(2.4, anchor, drone)
    assert estimate == pytest.approx(truth)
