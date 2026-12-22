"""Catenary geometry for a tether anchored to a fixed post."""

import json
import math
import os
from pathlib import Path


DEFAULT_CABLE_LENGTH_M = 2.4
DEFAULT_LINEAR_DENSITY_KG_M = 0.04
DEFAULT_GRAVITY_M_S2 = 9.81
DEFAULT_SUPPORT_CONNECTION_WORLD_M = (1.7, 0.0, 0.3515)
DEFAULT_SUPPORTED_LENGTH_M = 0.0


def finite_number(value, name, *, positive=False, nonnegative=False):
    """Convert a configuration value to a finite float and validate its sign."""
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} precisa ser numérico.") from error
    if not math.isfinite(number):
        raise ValueError(f"{name} precisa ser finito.")
    if positive and number <= 0.0:
        raise ValueError(f"{name} precisa ser positivo.")
    if nonnegative and number < 0.0:
        raise ValueError(f"{name} não pode ser negativo.")
    return number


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


def save_catenary_parameters_snapshot(output_directory, scenario_id):
    """Save the exact parameter and scenario selection used for a mission."""
    source_path = catenary_parameters_path()
    with source_path.open(encoding="utf-8") as source:
        parameters = json.load(source)
    validation = parameters.get("catenary_validation", {})
    if scenario_id in validation.get("scenarios", {}):
        validation["active_scenario"] = scenario_id
    output_path = Path(output_directory) / "parameters_used.json"
    with output_path.open("w", encoding="utf-8") as target:
        json.dump(parameters, target, indent=2, ensure_ascii=False)
        target.write("\n")
    return output_path


def catenary_configuration(parameters_path=None, scenario_id=None):
    """Load mission geometry and physics values from the package JSON."""
    path = Path(parameters_path) if parameters_path else catenary_parameters_path()
    with path.open(encoding="utf-8") as source:
        parameters = json.load(source)
    try:
        raw_num_links = parameters["num_links"]
        num_links_value = finite_number(raw_num_links, "num_links", positive=True)
        if not num_links_value.is_integer():
            raise ValueError("num_links precisa ser inteiro.")
        num_links = int(num_links_value)
        link_length = finite_number(parameters["length"], "length", positive=True)
    except KeyError as error:
        raise ValueError(f"Parâmetro obrigatório ausente: {error.args[0]}.") from error
    if "radius" in parameters:
        finite_number(parameters["radius"], "radius", positive=True)

    mission_configuration = parameters.get("catenary_validation")
    if not isinstance(mission_configuration, dict):
        raise ValueError(f"Seção catenary_validation ausente em {path}.")
    configuration = dict(mission_configuration)
    scenarios = configuration.get("scenarios", {})
    selected_scenario = (
        scenario_id
        or os.environ.get("DRONE_CATENARY_SCENARIO")
        or configuration.get("active_scenario")
    )
    if scenarios:
        if selected_scenario not in scenarios:
            available = ", ".join(sorted(scenarios))
            raise ValueError(
                f"Cenário de catenária '{selected_scenario}' não encontrado. "
                f"Disponíveis: {available}."
            )
        scenario = scenarios[selected_scenario]
        configuration.update(scenario)
        configuration["scenario_id"] = selected_scenario
    elif selected_scenario and "poses" not in configuration:
        raise ValueError("Nenhuma lista de poses foi definida para a missão.")
    pose_generation = parameters.get("pose_generation", {})
    configuration.setdefault(
        "minimum_cable_slack_m",
        pose_generation.get("minimum_cable_slack_m", 0.0),
    )
    configuration.setdefault("cable_length_m", num_links * link_length)
    configuration.setdefault("linear_density_kg_m", parameters.get(
        "densidade_linear", DEFAULT_LINEAR_DENSITY_KG_M
    ))
    configuration.setdefault(
        "gravity_m_s2",
        parameters.get("gravity_m_s2", DEFAULT_GRAVITY_M_S2),
    )
    configuration.setdefault("supported_length_m", DEFAULT_SUPPORTED_LENGTH_M)
    configuration.setdefault(
        "support_connection_world_m", DEFAULT_SUPPORT_CONNECTION_WORLD_M
    )
    configuration["num_links"] = num_links
    configuration["link_length_m"] = link_length
    configuration["radius_m"] = finite_number(
        parameters.get("radius", 0.003), "radius", positive=True
    )
    configuration["joint_limit_deg"] = finite_number(
        parameters.get("limite_junta_deg", 30.0),
        "limite_junta_deg",
        positive=True,
    )
    configuration["tip_joint_limit_deg"] = finite_number(
        parameters.get(
            "limite_junta_ponta_deg",
            parameters.get("limite_junta_deg", 30.0),
        ),
        "limite_junta_ponta_deg",
        positive=True,
    )
    configuration["cable_length_m"] = finite_number(
        configuration["cable_length_m"], "cable_length_m", positive=True
    )
    computed_length = num_links * link_length
    if not math.isclose(
        configuration["cable_length_m"], computed_length, rel_tol=1e-9, abs_tol=1e-9
    ):
        raise ValueError(
            "cable_length_m deve ser igual a num_links * length "
            f"({computed_length:.9g} m)."
        )
    configuration["linear_density_kg_m"] = finite_number(
        configuration["linear_density_kg_m"], "densidade_linear", positive=True
    )
    configuration["gravity_m_s2"] = finite_number(
        configuration["gravity_m_s2"], "gravity_m_s2", positive=True
    )
    configuration["supported_length_m"] = finite_number(
        configuration["supported_length_m"], "supported_length_m", nonnegative=True
    )
    if configuration["supported_length_m"] >= configuration["cable_length_m"]:
        raise ValueError("O trecho apoiado precisa ser menor que o comprimento total.")
    support = configuration["support_connection_world_m"]
    if not isinstance(support, (list, tuple)) or len(support) != 3:
        raise ValueError("support_connection_world_m precisa conter x, y e z.")
    configuration["support_connection_world_m"] = tuple(
        finite_number(value, f"support_connection_world_m[{index}]")
        for index, value in enumerate(support)
    )
    return configuration


def solve_catenary_between_endpoints(root_world, support_world, arc_length_m):
    """Solve a free catenary between arbitrary endpoint heights.

    The solution uses the horizontal span, vertical endpoint difference, and
    cable arc length. Neither endpoint is assumed to be the catenary low point.
    """
    root_world = tuple(finite_number(value, f"root_world[{index}]")
                       for index, value in enumerate(root_world))
    support_world = tuple(finite_number(value, f"support_world[{index}]")
                          for index, value in enumerate(support_world))
    arc_length_m = finite_number(arc_length_m, "arc_length_m", positive=True)
    if len(root_world) != 3 or len(support_world) != 3:
        raise ValueError("As extremidades da catenária precisam ser XYZ.")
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


def catenary_waypoints(
    parameters_path=None,
    scenario_id=None,
    pose_configs=None,
    configuration_override=None,
):
    """Return configured endpoint targets and arbitrary-height catenaries."""
    configuration = (
        dict(configuration_override)
        if configuration_override is not None
        else catenary_configuration(parameters_path, scenario_id)
    )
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
    poses = (
        list(pose_configs)
        if pose_configs is not None
        else configuration.get("poses")
    )
    if not isinstance(poses, list) or not poses:
        raise ValueError("catenary_validation.poses precisa ser uma lista não vazia.")
    if len(support) != 3:
        raise ValueError("support_connection_world_m precisa conter x, y e z.")
    if cable_length <= 0.0 or supported_length < 0.0 or free_length <= 0.0:
        raise ValueError("O trecho apoiado deixa comprimento insuficiente de cabo livre.")

    waypoints = []
    supported_direction_config = configuration.get(
        "supported_direction_horizontal_world_xy"
    )
    for index, pose_config in enumerate(poses, start=1):
        if not isinstance(pose_config, dict):
            raise ValueError(f"Pose {index} precisa ser um objeto JSON.")
        pose_number_value = finite_number(
            pose_config.get("pose", index), f"poses[{index - 1}].pose", positive=True
        )
        if not pose_number_value.is_integer():
            raise ValueError(f"O número da pose {index} precisa ser inteiro.")
        pose_number = int(pose_number_value)
        if pose_number != index:
            raise ValueError(
                "Os números das poses devem ser sequenciais e começar em 1."
            )
        root_values = pose_config.get("drone_attachment_world_m")
        if not isinstance(root_values, (list, tuple)) or len(root_values) != 3:
            raise ValueError(
                f"Pose {pose_number}: drone_attachment_world_m precisa conter x, y e z."
            )
        root = tuple(
            finite_number(value, f"pose {pose_number} root[{axis}]")
            for axis, value in zip("xyz", root_values)
        )
        if len(root) != 3:
            raise ValueError(
                f"Pose {pose_number}: drone_attachment_world_m precisa ter x, y e z."
            )
        solved = solve_catenary_between_endpoints(root, support, free_length)
        straight_distance = math.dist(root, support)
        cable_slack = free_length - straight_distance
        minimum_slack = finite_number(
            configuration.get("minimum_cable_slack_m", 0.0),
            "minimum_cable_slack_m",
            nonnegative=True,
        )
        if cable_slack < minimum_slack:
            raise ValueError(
                f"Pose {pose_number}: folga de cabo {cable_slack:.3f} m é menor "
                f"que o mínimo do cenário ({minimum_slack:.3f} m)."
            )
        if supported_direction_config is None:
            supported_direction = tuple(
                -value for value in solved["horizontal_direction_from_support"]
            )
        else:
            if not isinstance(supported_direction_config, (list, tuple)) \
                    or len(supported_direction_config) != 2:
                raise ValueError(
                    "supported_direction_horizontal_world_xy precisa conter X e Y."
                )
            dx, dy = (
                finite_number(value, f"supported_direction_horizontal_world_xy[{axis}]")
                for axis, value in zip("xy", supported_direction_config)
            )
            norm = math.hypot(dx, dy)
            if norm <= 0.0:
                raise ValueError("A direção do trecho apoiado não pode ser nula.")
            supported_direction = (dx / norm, dy / norm)

        azimuth_support_to_drone = math.atan2(
            solved["horizontal_direction_from_support"][1],
            solved["horizontal_direction_from_support"][0],
        )
        root_azimuth = math.atan2(
            -solved["horizontal_direction_from_support"][1],
            -solved["horizontal_direction_from_support"][0],
        )
        waypoint = {
            "pose": pose_number,
            "scenario_id": configuration.get("scenario_id", "legacy"),
            "scenario_name": configuration.get("name", "Configuração legada"),
            "acceptance_criteria": configuration.get("acceptance_criteria", {}),
            "straight_distance_m": straight_distance,
            "cable_slack_m": cable_slack,
            "num_links": configuration["num_links"],
            "link_length_m": configuration["link_length_m"],
            "radius_m": configuration["radius_m"],
            "theoretical_endpoint_slope_deg": solved["root_slope_deg"],
            "theoretical_drone_elevation_deg": solved["root_slope_deg"],
            "theoretical_support_elevation_deg": solved["support_slope_deg"],
            "theoretical_drone_beta_deg": -solved["root_slope_deg"],
            "theoretical_support_beta_deg": solved["support_slope_deg"],
            "azimuth_support_to_drone_rad": azimuth_support_to_drone,
            "azimuth_support_to_drone_deg": math.degrees(azimuth_support_to_drone),
            "theoretical_drone_alpha_deg": math.degrees(root_azimuth),
            "theoretical_support_alpha_deg": math.degrees(azimuth_support_to_drone),
            "angle_reference_convention": (
                "azimuth from world +X toward +Y; beta is elevation from "
                "horizontal; drone tangent points drone-to-post; support "
                "tangent points post-to-drone"
            ),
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
            "horizontal_direction_from_support": solved[
                "horizontal_direction_from_support"
            ],
            "supported_direction_horizontal_world_xy": supported_direction,
            "linear_density_kg_m": configuration["linear_density_kg_m"],
            "gravity_m_s2": configuration["gravity_m_s2"],
            "horizontal_span_m": solved["horizontal_span_m"],
            "vertical_rise_m": solved["vertical_delta_m"],
        }
        calculated_root = theoretical_cable_point_from_drone(0.0, waypoint)
        calculated_support = theoretical_cable_point_from_drone(free_length, waypoint)
        arc_length_reconstructed = waypoint["catenary_scale_m"] * (
            math.sinh(waypoint["catenary_u_root"])
            - math.sinh(waypoint["catenary_u_support"])
        )
        waypoint["target_height_consistency_error_m"] = abs(
            calculated_root[2] - root[2]
        )
        waypoint["target_position_consistency_error_m"] = math.dist(
            calculated_root, root
        )
        waypoint["support_position_consistency_error_m"] = math.dist(
            calculated_support, support
        )
        waypoint["arc_length_reconstructed_m"] = arc_length_reconstructed
        waypoint["arc_length_error_m"] = abs(arc_length_reconstructed - free_length)
        waypoints.append(waypoint)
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
    direction_x, direction_y = waypoint["supported_direction_horizontal_world_xy"]
    return support_x + deck_run * direction_x, support_y + deck_run * direction_y, support_z


def theoretical_tension_components_n(waypoint, endpoint):
    """Return cable force on an attachment as XYZ world components and norm.

    At the drone, the cable pulls toward the post. At the post, it pulls toward
    the drone. The force sensor's local-frame components need a frame transform
    before comparing individual XYZ values; the norm is frame-independent.
    """
    if endpoint == "drone":
        u = waypoint["catenary_u_root"]
        horizontal_sign = -1.0
    elif endpoint == "support":
        u = waypoint["catenary_u_support"]
        horizontal_sign = 1.0
    else:
        raise ValueError("endpoint deve ser 'drone' ou 'support'.")
    horizontal = (
        waypoint["linear_density_kg_m"]
        * waypoint["gravity_m_s2"]
        * waypoint["catenary_scale_m"]
    )
    vertical_tangent = horizontal * math.sinh(u)
    azimuth_x, azimuth_y = waypoint["horizontal_direction_from_support"]
    force_x = horizontal_sign * horizontal * azimuth_x
    force_y = horizontal_sign * horizontal * azimuth_y
    force_z = horizontal_sign * vertical_tangent
    magnitude = math.sqrt(force_x**2 + force_y**2 + force_z**2)
    return {
        "magnitude_N": magnitude,
        "horizontal_magnitude_N": horizontal,
        "vertical_signed_world_N": force_z,
        "force_world_x_N": force_x,
        "force_world_y_N": force_y,
        "force_world_z_N": force_z,
    }


def theoretical_drone_tension_n(waypoint):
    """Catenary tension magnitude at the drone endpoint of the free span."""
    return theoretical_tension_components_n(waypoint, "drone")["magnitude_N"]


def theoretical_support_tension_n(waypoint):
    """Tension magnitude at the post endpoint, which need not be lowest."""
    return theoretical_tension_components_n(waypoint, "support")["magnitude_N"]
