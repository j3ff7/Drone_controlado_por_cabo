"""Catenary geometry for a tether anchored to a fixed post."""

import math


CABLE_LENGTH_M = 2.4
LINEAR_DENSITY_KG_M = 0.04
GRAVITY_M_S2 = 9.81

SUPPORT_WORLD_X_M = 1.7
SUPPORT_WORLD_Y_M = 0.0
SUPPORT_WORLD_Z_M = 0.0
POST_HEIGHT_M = 0.15
CABLE_RADIUS_M = 0.0015
SUPPORT_CONNECTION_Z_M = POST_HEIGHT_M + CABLE_RADIUS_M

# With a narrow post, the full cable span is free; no length is assigned to a
# support-surface segment.
SUPPORTED_LENGTH_M = 0.0
FREE_LENGTH_M = CABLE_LENGTH_M
TOUCHDOWN_X_M = SUPPORT_WORLD_X_M
TOUCHDOWN_Y_M = SUPPORT_WORLD_Y_M
TOUCHDOWN_Z_M = SUPPORT_CONNECTION_Z_M

# Endpoint tangent angles define five distinct static catenaries. The lowest
# level is the cable tip at the post, which is the low point of the free span.
ENDPOINT_SLOPES_DEG = (60.0, 65.0, 70.0, 75.0, 80.0)
def catenary_waypoints():
    """Return five drone cable-root targets and their catenary parameters.

    The cable tip at the post is the lowest point; the full cable length is
    suspended between the post and drone.
    """
    if FREE_LENGTH_M <= 0.0:
        raise ValueError("O trecho apoiado deixa comprimento insuficiente de cabo livre.")

    waypoints = []
    for index, slope_deg in enumerate(ENDPOINT_SLOPES_DEG, start=1):
        slope = math.radians(slope_deg)
        tangent = math.tan(slope)
        u_end = math.asinh(tangent)
        scale = FREE_LENGTH_M / tangent
        horizontal_span = scale * u_end
        vertical_rise = scale * (math.sqrt(1.0 + tangent * tangent) - 1.0)

        root = (
            TOUCHDOWN_X_M - horizontal_span,
            TOUCHDOWN_Y_M,
            TOUCHDOWN_Z_M + vertical_rise,
        )
        waypoints.append(
            {
                "pose": index,
                "endpoint_slope_deg": slope_deg,
                "drone_attachment_world": root,
                "support_touchdown_world": (
                    TOUCHDOWN_X_M,
                    TOUCHDOWN_Y_M,
                    TOUCHDOWN_Z_M,
                ),
                "support_connection_world": (
                    SUPPORT_WORLD_X_M,
                    SUPPORT_WORLD_Y_M,
                    SUPPORT_CONNECTION_Z_M,
                ),
                "catenary_scale_m": scale,
                "free_length_m": FREE_LENGTH_M,
                "supported_length_m": SUPPORTED_LENGTH_M,
                "horizontal_span_m": horizontal_span,
                "vertical_rise_m": vertical_rise,
            }
        )
    return tuple(waypoints)


def catenary_point_from_touchdown(arc_length_m, scale_m):
    """Point on the free catenary, measured from its low post attachment."""
    arc = max(0.0, min(FREE_LENGTH_M, arc_length_m))
    u = math.asinh(arc / scale_m)
    return (
        TOUCHDOWN_X_M - scale_m * u,
        TOUCHDOWN_Y_M,
        TOUCHDOWN_Z_M + scale_m * (math.cosh(u) - 1.0),
    )


def theoretical_cable_point_from_drone(arc_length_m, waypoint):
    """Point on the complete ideal path, ordered from drone to support."""
    arc = max(0.0, min(CABLE_LENGTH_M, arc_length_m))
    free_length = waypoint["free_length_m"]
    if arc <= free_length:
        return catenary_point_from_touchdown(
            free_length - arc,
            waypoint["catenary_scale_m"],
        )

    supported_arc = arc - free_length
    deck_run = min(supported_arc, SUPPORTED_LENGTH_M)
    x = TOUCHDOWN_X_M + deck_run
    return x, SUPPORT_WORLD_Y_M, SUPPORT_CONNECTION_Z_M


def theoretical_drone_tension_n(waypoint):
    """Catenary tension magnitude at the drone endpoint of the free span."""
    slope = math.radians(waypoint["endpoint_slope_deg"])
    horizontal_tension = (
        LINEAR_DENSITY_KG_M
        * GRAVITY_M_S2
        * waypoint["catenary_scale_m"]
    )
    return horizontal_tension / math.cos(slope)


def theoretical_support_tension_n(waypoint):
    """Tension magnitude at the low post endpoint (horizontal component)."""
    return (
        LINEAR_DENSITY_KG_M
        * GRAVITY_M_S2
        * waypoint["catenary_scale_m"]
    )
