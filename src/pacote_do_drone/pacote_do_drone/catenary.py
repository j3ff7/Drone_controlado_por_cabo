"""Catenary geometry for a tether anchored to a fixed post."""

import json
import math
from pathlib import Path


DEFAULT_CABLE_LENGTH_M = 2.4
DEFAULT_LINEAR_DENSITY_KG_M = 0.04
DEFAULT_GRAVITY_M_S2 = 9.81
DEFAULT_SUPPORT_CONNECTION_WORLD_M = (1.7, 0.0, 0.3515)
DEFAULT_SUPPORTED_LENGTH_M = 0.0


def catenary_parameters_path():
    """Locate the shared catenary parameter file in source or install space."""
    source_path = (
        Path(__file__).resolve().parents[1]
        / "tether_package"
        / "parameters"
        / "tether_parameters_catenary.json"
    )
    try:
        from ament_index_python.packages import get_package_share_directory

        installed_path = (
            Path(get_package_share_directory("pacote_do_drone"))
            / "parameters"
            / "tether_parameters_catenary.json"
        )
        if installed_path.is_file():
            return installed_path
    except (ImportError, LookupError):
        pass
    return source_path


def catenary_configuration(parameters_path=None):
    """Load mission geometry and physics values from the package JSON."""
    path = Path(parameters_path) if parameters_path else catenary_parameters_path()
    with path.open(encoding="utf-8") as source:
        parameters = json.load(source)
    mission_configuration = parameters.get("catenary_validation")
    if not isinstance(mission_configuration, dict):
        raise ValueError(f"Seção catenary_validation ausente em {path}.")
    configuration = dict(mission_configuration)
    configuration.setdefault(
        "cable_length_m",
        float(parameters["num_links"]) * float(parameters["length"]),
    )
    configuration.setdefault(
        "linear_density_kg_m",
        float(parameters.get("densidade_linear", DEFAULT_LINEAR_DENSITY_KG_M)),
    )
    configuration.setdefault("gravity_m_s2", DEFAULT_GRAVITY_M_S2)
    configuration.setdefault("supported_length_m", DEFAULT_SUPPORTED_LENGTH_M)
    configuration.setdefault(
        "support_connection_world_m", DEFAULT_SUPPORT_CONNECTION_WORLD_M
    )
    return configuration


def solve_catenary_between_endpoints(root_world, support_world, arc_length_m):
    """Solve a free catenary between arbitrary endpoint heights.

    The solution uses the horizontal span, vertical endpoint difference, and
    cable arc length. Neither endpoint is assumed to be the catenary low point.
    """
    root_world = tuple(float(value) for value in root_world)
    support_world = tuple(float(value) for value in support_world)
    if len(root_world) != 3 or len(support_world) != 3:
        raise ValueError("As extremidades da catenária precisam ser XYZ.")
    if arc_length_m <= 0.0:
        raise ValueError("O comprimento livre do cabo precisa ser positivo.")

    dx = root_world[0] - support_world[0]
    dy = root_world[1] - support_world[1]
    horizontal_span = math.hypot(dx, dy)
    vertical_delta = root_world[2] - support_world[2]
    straight_distance = math.hypot(horizontal_span, vertical_delta)
    if horizontal_span <= 0.0:
        raise ValueError("A distância horizontal entre as extremidades deve ser positiva.")
    if arc_length_m <= straight_distance:
        raise ValueError(
            "O comprimento livre precisa ser maior que a distância reta entre "
            "drone e poste para formar uma catenária."
        )
    if abs(vertical_delta) >= arc_length_m:
        raise ValueError("A diferença vertical não pode exceder o comprimento do cabo.")

    midpoint_parameter = math.atanh(vertical_delta / arc_length_m)
    ratio = horizontal_span * math.cosh(midpoint_parameter) / arc_length_m
    if not 0.0 < ratio < 1.0:
        raise ValueError("Não há solução de catenária para estes extremos e comprimento.")

    def ratio_for_q(value):
        if value > 40.0:
            return 0.0
        return value / math.sinh(value)

    low, high = 1e-12, 1.0
    while ratio_for_q(high) > ratio:
        high *= 2.0
        if high > 40.0:
            raise ValueError("Não foi possível resolver os parâmetros da catenária.")

    for _ in range(100):
        middle = 0.5 * (low + high)
        if ratio_for_q(middle) > ratio:
            low = middle
        else:
            high = middle

    half_span_parameter = 0.5 * (low + high)
    scale = horizontal_span / (2.0 * half_span_parameter)
    u_support = midpoint_parameter - half_span_parameter
    u_root = midpoint_parameter + half_span_parameter
    root_slope_deg = math.degrees(math.atan(math.sinh(u_root)))
    support_slope_deg = math.degrees(math.atan(math.sinh(u_support)))
    return {
        "catenary_scale_m": scale,
        "u_support": u_support,
        "u_root": u_root,
        "catenary_u_support": u_support,
        "catenary_u_root": u_root,
        "root_slope_deg": root_slope_deg,
        "support_slope_deg": support_slope_deg,
        "horizontal_span_m": horizontal_span,
        "vertical_delta_m": vertical_delta,
        "horizontal_direction_from_support": (dx / horizontal_span, dy / horizontal_span),
    }


def catenary_waypoints(parameters_path=None):
    """Return configured endpoint targets and arbitrary-height catenaries."""
    configuration = catenary_configuration(parameters_path)
    cable_length = float(
        configuration.get("cable_length_m", DEFAULT_CABLE_LENGTH_M)
    )
    supported_length = float(
        configuration.get("supported_length_m", DEFAULT_SUPPORTED_LENGTH_M)
    )
    free_length = cable_length - supported_length
    support = tuple(
        float(value)
        for value in configuration.get(
            "support_connection_world_m",
            DEFAULT_SUPPORT_CONNECTION_WORLD_M,
        )
    )
    poses = configuration.get("poses")
    if not isinstance(poses, list) or not poses:
        raise ValueError("catenary_validation.poses precisa ser uma lista não vazia.")
    if len(support) != 3:
        raise ValueError("support_connection_world_m precisa conter x, y e z.")
    if cable_length <= 0.0 or supported_length < 0.0 or free_length <= 0.0:
        raise ValueError("O trecho apoiado deixa comprimento insuficiente de cabo livre.")

    waypoints = []
    for index, pose_config in enumerate(poses, start=1):
        pose_number = int(pose_config.get("pose", index))
        if pose_number != index:
            raise ValueError(
                "Os números das poses devem ser sequenciais e começar em 1."
            )
        root = tuple(
            float(value)
            for value in pose_config["drone_attachment_world_m"]
        )
        if len(root) != 3:
            raise ValueError(
                f"Pose {pose_number}: drone_attachment_world_m precisa ter x, y e z."
            )
        solved = solve_catenary_between_endpoints(root, support, free_length)
        waypoints.append(
            {
                "pose": pose_number,
                "theoretical_endpoint_slope_deg": solved["root_slope_deg"],
                "drone_attachment_world": root,
                "drone_attachment_theory_world": root,
                "support_touchdown_world": support,
                "support_connection_world": support,
                "catenary_scale_m": solved["catenary_scale_m"],
                "catenary_u_support": solved["u_support"],
                "catenary_u_root": solved["u_root"],
                "catenary_u_end": solved["u_root"],
                "support_endpoint_slope_deg": solved["support_slope_deg"],
                "cable_length_m": cable_length,
                "free_length_m": free_length,
                "supported_length_m": supported_length,
                "horizontal_direction_from_support": solved["horizontal_direction_from_support"],
                "target_height_consistency_error_m": 0.0,
                "linear_density_kg_m": float(
                    configuration.get(
                        "linear_density_kg_m", DEFAULT_LINEAR_DENSITY_KG_M
                    )
                ),
                "gravity_m_s2": float(
                    configuration.get("gravity_m_s2", DEFAULT_GRAVITY_M_S2)
                ),
                "horizontal_span_m": solved["horizontal_span_m"],
                "vertical_rise_m": solved["vertical_delta_m"],
            }
        )
    return tuple(waypoints)


def catenary_point_from_touchdown(arc_length_m, scale_m, waypoint):
    """Point on the curve, at an arc distance from the post endpoint."""
    arc = max(0.0, min(waypoint["free_length_m"], arc_length_m))
    u = math.asinh(math.sinh(waypoint["catenary_u_support"]) + arc / scale_m)
    support_x, support_y, support_z = waypoint["support_connection_world"]
    direction_x, direction_y = waypoint["horizontal_direction_from_support"]
    horizontal_distance = scale_m * (u - waypoint["catenary_u_support"])
    return (
        support_x + direction_x * horizontal_distance,
        support_y + direction_y * horizontal_distance,
        support_z + scale_m * (
            math.cosh(u) - math.cosh(waypoint["catenary_u_support"])
        ),
    )


def theoretical_cable_point_from_drone(arc_length_m, waypoint):
    """Point on the complete ideal path, ordered from drone to support."""
    arc = max(0.0, min(waypoint["cable_length_m"], arc_length_m))
    free_length = waypoint["free_length_m"]
    if arc <= free_length:
        u = math.asinh(
            math.sinh(waypoint["catenary_u_root"])
            - arc / waypoint["catenary_scale_m"]
        )
        support_x, support_y, support_z = waypoint["support_connection_world"]
        direction_x, direction_y = waypoint["horizontal_direction_from_support"]
        horizontal_distance = waypoint["catenary_scale_m"] * (
            u - waypoint["catenary_u_support"]
        )
        return (
            support_x + direction_x * horizontal_distance,
            support_y + direction_y * horizontal_distance,
            support_z + waypoint["catenary_scale_m"] * (
                math.cosh(u) - math.cosh(waypoint["catenary_u_support"])
            ),
        )

    supported_arc = arc - free_length
    deck_run = min(supported_arc, waypoint["supported_length_m"])
    support_x, support_y, support_z = waypoint["support_connection_world"]
    return support_x + deck_run, support_y, support_z


def theoretical_drone_tension_n(waypoint):
    """Catenary tension magnitude at the drone endpoint of the free span."""
    return (
        waypoint["linear_density_kg_m"]
        * waypoint["gravity_m_s2"]
        * waypoint["catenary_scale_m"]
        * math.cosh(waypoint["catenary_u_root"])
    )


def theoretical_support_tension_n(waypoint):
    """Tension magnitude at the post endpoint, which need not be lowest."""
    return (
        waypoint["linear_density_kg_m"]
        * waypoint["gravity_m_s2"]
        * waypoint["catenary_scale_m"]
        * math.cosh(waypoint["catenary_u_support"])
    )
