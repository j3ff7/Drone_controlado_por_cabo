"""Generate and validate reproducible catenary pose banks."""

import hashlib
import json
import math
import random
import statistics
import xml.etree.ElementTree as ET
from pathlib import Path

from pacote_do_drone.catenary import (
    catenary_configuration,
    catenary_parameters_path,
    catenary_waypoints,
    theoretical_cable_point_from_drone,
    theoretical_drone_tension_n,
)


SOLVER_SCHEMA_VERSION = 1


def default_bank_path():
    source = (
        Path(__file__).resolve().parents[1]
        / "tether_package"
        / "parameters"
        / "catenary_pose_bank.json"
    )
    if source.parent.is_dir():
        return source
    try:
        from ament_index_python.packages import get_package_share_directory

        installed = (
            Path(get_package_share_directory("pacote_do_drone"))
            / "parameters"
            / "catenary_pose_bank.json"
        )
        return installed
    except (ImportError, LookupError):
        pass
    return source


def physical_signature(parameters_path=None):
    """Hash the physical/model values that determine candidate validity."""
    path = Path(parameters_path) if parameters_path else catenary_parameters_path()
    with path.open(encoding="utf-8") as source:
        parameters = json.load(source)
    configuration = catenary_configuration(path, scenario_id="baseline_5")
    model_root = Path(__file__).resolve().parents[1] / "models"
    model_files = (
        model_root / "build_tether.py",
        model_root / "models_sim" / "catenary_post" / "model.sdf",
        model_root / "models_sim" / "tethered_system" / "world.sdf",
    )
    model_hash = hashlib.sha256()
    for model_file in model_files:
        model_hash.update(model_file.name.encode("utf-8"))
        model_hash.update(model_file.read_bytes())
    physics = {
        "solver_schema_version": SOLVER_SCHEMA_VERSION,
        "num_links": configuration["num_links"],
        "link_length_m": configuration["link_length_m"],
        "cable_radius_m": configuration["radius_m"],
        "linear_density_kg_m": configuration["linear_density_kg_m"],
        "gravity_m_s2": configuration["gravity_m_s2"],
        "free_length_m": (
            configuration["cable_length_m"]
            - configuration["supported_length_m"]
        ),
        "minimum_cable_slack_m": configuration[
            "minimum_cable_slack_m"
        ],
        "model_files_signature_sha256": model_hash.hexdigest(),
        "support_connection_world_m": configuration[
            "support_connection_world_m"
        ],
        "post_collision_geometry": _post_collision_geometry(),
        "joint_limit_deg": parameters.get("limite_junta_deg"),
        "tip_joint_limit_deg": parameters.get("limite_junta_ponta_deg"),
    }
    canonical = json.dumps(physics, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest(), physics


def _post_collision_geometry():
    model_path = (
        Path(__file__).resolve().parents[1]
        / "models"
        / "models_sim"
        / "catenary_post"
        / "model.sdf"
    )
    if not model_path.is_file():
        raise FileNotFoundError(f"Modelo do poste não encontrado: {model_path}")
    model = ET.parse(model_path).getroot()
    collision = model.find(".//collision")
    if collision is None:
        raise ValueError(f"O modelo não contém colisão: {model_path}")
    cylinder = collision.find("./geometry/cylinder")
    if cylinder is None:
        raise ValueError("A colisão do poste precisa ser cilíndrica.")
    pose_values = (collision.findtext("pose") or "0 0 0 0 0 0").split()
    return {
        "radius_m": float(cylinder.findtext("radius")),
        "height_m": float(cylinder.findtext("length")),
        "center_z_m": float(pose_values[2]),
    }


def _segment_bends(waypoint):
    """Estimate link-to-link articulation from the 40-link catenary."""
    segment_count = waypoint["num_links"]
    points = [
        theoretical_cable_point_from_drone(
            waypoint["free_length_m"] * index / segment_count,
            waypoint,
        )
        for index in range(segment_count + 1)
    ]
    directions = []
    for first, second in zip(points, points[1:]):
        length = math.dist(first, second)
        if length <= 1e-9:
            raise ValueError("Segmento teórico degenerado.")
        directions.append(tuple((b - a) / length for a, b in zip(first, second)))
    bends = []
    for first, second in zip(directions, directions[1:]):
        cosine = max(-1.0, min(1.0, sum(a * b for a, b in zip(first, second))))
        bends.append(math.degrees(math.acos(cosine)))
    horizontal_x, horizontal_y = waypoint["horizontal_direction_from_support"]
    support_slope = math.tan(math.radians(waypoint["theoretical_support_elevation_deg"]))
    tangent_norm = math.sqrt(horizontal_x**2 + horizontal_y**2 + support_slope**2)
    drone_to_support_tangent = (
        -horizontal_x / tangent_norm,
        -horizontal_y / tangent_norm,
        -support_slope / tangent_norm,
    )
    cosine = max(
        -1.0,
        min(1.0, sum(a * b for a, b in zip(directions[-1], drone_to_support_tangent))),
    )
    support_bend = math.degrees(math.acos(cosine))
    return bends, support_bend


def validate_candidate(
    root_world,
    *,
    configuration,
    workspace_bounds,
    max_tension_n=None,
    post_geometry=None,
):
    """Return a calculated pose or a clear rejection reason."""
    root_world = tuple(float(value) for value in root_world)
    if len(root_world) != 3 or not all(math.isfinite(value) for value in root_world):
        return None, "non_finite_or_invalid_xyz"
    for axis, value in zip("xyz", root_world):
        low, high = workspace_bounds[axis]
        if not low <= value <= high:
            return None, f"outside_workspace_{axis}"
    try:
        waypoint = catenary_waypoints(
            pose_configs=[
                {"pose": 1, "drone_attachment_world_m": list(root_world)}
            ],
            configuration_override=configuration,
        )[0]
    except (ArithmeticError, KeyError, TypeError, ValueError) as error:
        message = str(error)
        if "folga de cabo" in message:
            return None, "minimum_cable_slack"
        if "distância horizontal" in message:
            return None, "zero_horizontal_span"
        return None, "no_catenary_solution"

    tension_n = theoretical_drone_tension_n(waypoint)
    if not math.isfinite(tension_n):
        return None, "non_finite_tension"
    if max_tension_n is not None and tension_n > max_tension_n:
        return None, "theoretical_tension_limit"

    cable_collision_radius = 0.5 * waypoint["radius_m"]
    points = [
        theoretical_cable_point_from_drone(
            waypoint["free_length_m"] * index / 480.0,
            waypoint,
        )
        for index in range(481)
    ]
    if any(
        not all(math.isfinite(value) for value in point)
        for point in points
    ):
        return None, "non_finite_catenary_points"
    if min(point[2] for point in points) < cable_collision_radius:
        return None, "predicted_ground_collision"

    post_geometry = post_geometry or _post_collision_geometry()
    support_x, support_y, _ = waypoint["support_connection_world"]
    post_bottom = post_geometry["center_z_m"] - post_geometry["height_m"] / 2
    post_top = post_geometry["center_z_m"] + post_geometry["height_m"] / 2
    post_clearance_radius = post_geometry["radius_m"] + cable_collision_radius
    # The terminal physical link contains the post joint/attachment region.
    # Permit contact only inside that one-link connection envelope.
    attachment_exclusion_m = waypoint["link_length_m"]
    check_until_arc_m = waypoint["free_length_m"] - attachment_exclusion_m
    for index, point in enumerate(points[:-1]):
        arc_m = waypoint["free_length_m"] * index / 480.0
        if arc_m > check_until_arc_m:
            continue
        radial = math.hypot(point[0] - support_x, point[1] - support_y)
        if (
            radial < post_clearance_radius
            and post_bottom - cable_collision_radius
            <= point[2]
            <= post_top + cable_collision_radius
        ):
            return None, "predicted_post_collision"

    bends, support_bend = _segment_bends(waypoint)
    joint_limit = float(configuration.get("joint_limit_deg", 30.0))
    tip_joint_limit = float(configuration.get("tip_joint_limit_deg", 40.0))
    if max(bends, default=0.0) > joint_limit:
        return None, "predicted_internal_joint_limit"
    if support_bend > tip_joint_limit:
        return None, "predicted_tip_joint_limit"

    pose = {
        "pose_id": "",
        "drone_attachment_world_m": list(root_world),
        "support_connection_world_m": list(waypoint["support_connection_world"]),
        "cable_length_m": waypoint["cable_length_m"],
        "free_length_m": waypoint["free_length_m"],
        "horizontal_distance_m": waypoint["horizontal_span_m"],
        "straight_distance_m": waypoint["straight_distance_m"],
        "slack_m": waypoint["cable_slack_m"],
        "theoretical_endpoint_slope_deg": waypoint[
            "theoretical_endpoint_slope_deg"
        ],
        "theoretical_drone_alpha_deg": waypoint["theoretical_drone_alpha_deg"],
        "theoretical_drone_beta_deg": waypoint["theoretical_drone_beta_deg"],
        "theoretical_anchor_tension_N": tension_n,
        "max_internal_joint_bend_deg": max(bends, default=0.0),
        "support_joint_bend_deg": support_bend,
        "minimum_cable_height_m": min(point[2] for point in points),
    }
    return pose, None


def _normalized_features(candidates):
    feature_keys = (
        "slack_m",
        "horizontal_distance_m",
        "theoretical_endpoint_slope_deg",
        "theoretical_anchor_tension_N",
        "drone_attachment_world_m",
    )
    values = []
    for candidate in candidates:
        row = []
        for key in feature_keys:
            current = candidate[key] if isinstance(candidate[key], list) else [candidate[key]]
            row.extend(float(value) for value in current)
        values.append(row)
    columns = list(zip(*values))
    ranges = [max(column) - min(column) for column in columns]
    return [
        [value / span if span > 1e-12 else 0.0 for value, span in zip(row, ranges)]
        for row in values
    ]


def select_diverse(candidates, count, seed):
    """Greedy maximin selection from the valid candidate pool."""
    if count > len(candidates):
        raise ValueError("Há menos candidatos válidos que a quantidade pedida.")
    rng = random.Random(seed)
    features = _normalized_features(candidates)
    selected = [rng.randrange(len(candidates))]
    remaining = set(range(len(candidates))) - set(selected)
    while len(selected) < count:
        next_index = max(
            remaining,
            key=lambda index: min(
                sum((a - b) ** 2 for a, b in zip(features[index], features[chosen]))
                for chosen in selected
            ),
        )
        selected.append(next_index)
        remaining.remove(next_index)
    return [candidates[index] for index in selected]


def generate_pose_bank(
    *,
    count,
    generation_seed,
    workspace_bounds,
    max_tension_n,
    parameters_path=None,
    max_attempts=None,
):
    """Generate a space-filling, physically screened bank."""
    if count < 1:
        raise ValueError("count deve ser pelo menos 1.")
    if max_tension_n is not None:
        if not math.isfinite(max_tension_n) or max_tension_n <= 0.0:
            raise ValueError(
                "max_tension_n deve ser positivo e finito quando informado."
            )
    for axis in "xyz":
        low, high = workspace_bounds[axis]
        if not math.isfinite(low) or not math.isfinite(high) or low >= high:
            raise ValueError(f"Limites inválidos para o eixo {axis}.")

    config = catenary_configuration(parameters_path, scenario_id="baseline_5")
    raw_parameters_path = (
        Path(parameters_path) if parameters_path else catenary_parameters_path()
    )
    with raw_parameters_path.open(encoding="utf-8") as source:
        raw_parameters = json.load(source)
    generation = raw_parameters.get("pose_generation", {})
    min_slack = float(generation.get("minimum_cable_slack_m", 0.15))
    config["minimum_cable_slack_m"] = min_slack
    config["joint_limit_deg"] = float(raw_parameters["limite_junta_deg"])
    signature, physics = physical_signature(raw_parameters_path)
    post_geometry = _post_collision_geometry()

    max_attempts = max_attempts or count * 1000
    rng = random.Random(generation_seed)
    accepted = []
    rejected = {}
    # Latin-hypercube batches spread candidates across the configured envelope.
    batch_size = min(max(count * 12, 120), 1200)
    attempts = 0
    while len(accepted) < count and attempts < max_attempts:
        remaining = max_attempts - attempts
        size = min(batch_size, remaining)
        coordinates = {}
        for axis in "xyz":
            low, high = workspace_bounds[axis]
            strata = list(range(size))
            rng.shuffle(strata)
            coordinates[axis] = [
                low + (high - low) * (stratum + rng.random()) / size
                for stratum in strata
            ]
        for index in range(size):
            attempts += 1
            root = tuple(round(coordinates[axis][index], 4) for axis in "xyz")
            pose, reason = validate_candidate(
                root,
                configuration=config,
                workspace_bounds=workspace_bounds,
                max_tension_n=None,
                post_geometry=post_geometry,
            )
            if reason:
                rejected[reason] = rejected.get(reason, 0) + 1
            else:
                accepted.append(pose)
        if attempts >= max_attempts:
            break

    if len(accepted) < count:
        raise ValueError(
            f"Foram encontradas {len(accepted)} poses válidas de {count} pedidas "
            f"após {attempts} tentativas. Rejeições: {json.dumps(rejected, sort_keys=True)}"
        )
    diverse = select_diverse(accepted, count, seed=generation_seed)
    bank_id = f"random_{count:03d}_seed_{generation_seed}"
    for index, pose in enumerate(diverse, start=1):
        pose["pose_id"] = f"{bank_id}_P{index:04d}"

    numeric_metrics = (
        "slack_m",
        "horizontal_distance_m",
        "straight_distance_m",
        "theoretical_endpoint_slope_deg",
        "theoretical_anchor_tension_N",
    )
    statistics_by_metric = {
        key: {
            "min": min(pose[key] for pose in diverse),
            "mean": statistics.fmean(pose[key] for pose in diverse),
            "max": max(pose[key] for pose in diverse),
        }
        for key in numeric_metrics
    }
    return {
        "schema_version": SOLVER_SCHEMA_VERSION,
        "bank_id": bank_id,
        "generation_seed": generation_seed,
        "requested_count": count,
        "valid_count": len(diverse),
        "attempted_count": attempts,
        "rejected_count": sum(rejected.values()),
        "rejected_by_reason": rejected,
        "parameters_signature_sha256": signature,
        "physical_parameters": physics,
        "workspace_bounds_world_m": {
            axis: list(workspace_bounds[axis]) for axis in "xyz"
        },
        "maximum_theoretical_anchor_tension_N": max_tension_n,
        "minimum_cable_slack_m": min_slack,
        "post_collision_geometry": post_geometry,
        "distribution": statistics_by_metric,
        "poses": diverse,
    }


def load_and_check_bank(bank_path, parameters_path=None):
    """Load a bank and reject one generated from different physics."""
    bank_path = Path(bank_path)
    with bank_path.open(encoding="utf-8") as source:
        bank = json.load(source)
    current_signature, current_physics = physical_signature(parameters_path)
    if bank.get("parameters_signature_sha256") != current_signature:
        raise ValueError(
            "Banco incompatível com os parâmetros físicos atuais. "
            "Gere novamente o banco antes de executar a missão."
        )
    serialized_physics = json.loads(json.dumps(current_physics))
    if bank.get("physical_parameters") != serialized_physics:
        raise ValueError("Os metadados físicos do banco não correspondem à assinatura.")
    if not math.isclose(
        float(bank.get("minimum_cable_slack_m", math.nan)),
        float(current_physics["minimum_cable_slack_m"]),
        rel_tol=0.0,
        abs_tol=1e-9,
    ):
        raise ValueError("A folga mínima do banco difere da configuração atual.")
    poses = bank.get("poses", [])
    if len(poses) != bank.get("valid_count") or not poses:
        raise ValueError("O banco não contém a quantidade de poses declarada.")
    ids = [pose.get("pose_id") for pose in poses]
    if len(set(ids)) != len(ids) or any(not pose_id for pose_id in ids):
        raise ValueError("O banco contém IDs de pose ausentes ou duplicados.")
    workspace = bank.get("workspace_bounds_world_m", {})
    workspace_bounds = {
        axis: tuple(float(value) for value in workspace[axis])
        for axis in "xyz"
    }
    configuration = catenary_configuration(
        parameters_path,
        scenario_id="baseline_5",
    )
    configuration["minimum_cable_slack_m"] = float(
        bank["minimum_cable_slack_m"]
    )
    configuration["joint_limit_deg"] = float(bank["physical_parameters"]["joint_limit_deg"])
    max_tension = float(bank["maximum_theoretical_anchor_tension_N"])
    post_geometry = _post_collision_geometry()
    for pose in poses:
        calculated, reason = validate_candidate(
            pose["drone_attachment_world_m"],
            configuration=configuration,
            max_tension_n=max_tension,
            workspace_bounds=workspace_bounds,
            post_geometry=post_geometry,
        )
        if reason:
            raise ValueError(
                f"Pose {pose.get('pose_id')} deixou de ser válida: {reason}."
            )
        for key in ("straight_distance_m", "slack_m", "theoretical_anchor_tension_N"):
            if not math.isclose(
                float(pose[key]),
                float(calculated[key]),
                rel_tol=1e-6,
                abs_tol=1e-5,
            ):
                raise ValueError(
                    f"Banco inválido: propriedade {key} divergente na "
                    f"pose {pose.get('pose_id')}."
                )
    return bank
