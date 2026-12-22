"""Campanha de validação de catenária: 100 poses em 10 pacotes."""

import copy
import json
import os
import random
import shutil
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor

from pacote_do_drone.catenary import (
    catenary_configuration,
    catenary_parameters_path,
    catenary_waypoints,
)
from pacote_do_drone.pose_bank import (
    default_bank_path,
    load_and_check_bank,
    physical_signature,
)
from pacote_do_drone.validation_collector import ColetorValidacao
from pacote_do_drone.post_validation_mission import (
    DWELL_SECONDS,
    POSITION_TOLERANCE_M,
    MissionValidacaoPoste,
)

SUPPORT_DRIFT_TOLERANCE_M = 0.02
ANALYSIS_STABILIZATION_SECONDS = 5.0
SAMPLES_PER_PACKAGE = 10
EXPECTED_SAMPLE_COUNT = 100


def mission_plan_from_environment():
    mode = os.environ.get("DRONE_VALIDATION_MODE", "baseline_5")

    if mode == "baseline_5":
        waypoints = list(catenary_waypoints())
        for index, waypoint in enumerate(waypoints, start=1):
            waypoint["pose"] = index
            waypoint["scenario_id"] = "baseline_5"
            waypoint["measurement_role"] = "sample"
        return tuple(waypoints), {
            "mode": mode,
            "bank_id": None,
            "generation_seed": None,
            "order_seed": None,
            "package_count": 1,
            "sample_count": len(waypoints),
            "total_visits": len(waypoints),
        }

    if mode != "random_validation":
        raise ValueError(
            "DRONE_VALIDATION_MODE deve ser 'baseline_5' ou 'random_validation'."
        )

    bank_path = Path(
        os.environ.get("DRONE_POSE_BANK", str(default_bank_path()))
    ).expanduser()
    bank = load_and_check_bank(bank_path)
    poses = list(bank.get("poses", []))
    if len(poses) != bank.get("valid_count"):
        raise ValueError("O banco de poses está incompleto ou inconsistente.")
    if len(poses) != EXPECTED_SAMPLE_COUNT:
        raise ValueError(
            f"A campanha exige {EXPECTED_SAMPLE_COUNT} poses; "
            f"o banco contém {len(poses)}."
        )

    order_seed = int(
        os.environ.get("DRONE_POSE_ORDER_SEED", bank["generation_seed"])
    )
    random.Random(order_seed).shuffle(poses)

    configuration = catenary_configuration()
    configuration["minimum_cable_slack_m"] = float(
        bank["minimum_cable_slack_m"]
    )
    pose_configs = [
        {
            "pose": index,
            "drone_attachment_world_m": pose["drone_attachment_world_m"],
        }
        for index, pose in enumerate(poses, start=1)
    ]
    calculated = list(
        catenary_waypoints(
            pose_configs=pose_configs,
            configuration_override=configuration,
        )
    )
    if len(calculated) != EXPECTED_SAMPLE_COUNT:
        raise RuntimeError("O cálculo não retornou exatamente 100 poses.")

    for waypoint, bank_pose in zip(calculated, poses):
        waypoint["pose_id"] = bank_pose["pose_id"]
        waypoint["scenario_id"] = mode
        waypoint["scenario_name"] = bank["bank_id"]
        waypoint["measurement_role"] = "sample"

    # Ponto de controle: pose configurada no cenário catenary_validation.
    with catenary_parameters_path().open(encoding="utf-8") as source:
        parameters = json.load(source)
    control_number = int(
        parameters.get("pose_generation", {}).get(
            "drift_control_pose_number", 3
        )
    )
    baseline = list(catenary_waypoints())
    if not 1 <= control_number <= len(baseline):
        raise ValueError(
            "drift_control_pose_number está fora do intervalo de poses "
            "configurado em catenary_validation.poses."
        )

    control_template = copy.deepcopy(baseline[control_number - 1])
    control_template.update({
        "pose_id": f"baseline_5_{control_number:03d}",
        "scenario_id": mode,
        "scenario_name": bank["bank_id"],
    })

    campaign = []
    sequence = 1
    sample_cursor = 0
    package_count = EXPECTED_SAMPLE_COUNT // SAMPLES_PER_PACKAGE

    for package_id in range(1, package_count + 1):
        start = copy.deepcopy(control_template)
        start.update({
            "pose": sequence,
            "package_id": package_id,
            "sample_index": None,
            "measurement_role": "drift_control_start",
        })
        campaign.append(start)
        sequence += 1

        package_samples = calculated[
            sample_cursor:sample_cursor + SAMPLES_PER_PACKAGE
        ]
        for local_index, sample in enumerate(package_samples, start=1):
            item = copy.deepcopy(sample)
            item.update({
                "pose": sequence,
                "package_id": package_id,
                "sample_index": sample_cursor + local_index,
                "measurement_role": "sample",
            })
            campaign.append(item)
            sequence += 1

        sample_cursor += len(package_samples)

        end = copy.deepcopy(control_template)
        end.update({
            "pose": sequence,
            "package_id": package_id,
            "sample_index": None,
            "measurement_role": "drift_control_end",
        })
        campaign.append(end)
        sequence += 1

    if sample_cursor != EXPECTED_SAMPLE_COUNT or len(campaign) != 120:
        raise RuntimeError("Plano da campanha inconsistente: esperado 100 + 20 visitas.")

    return tuple(campaign), {
        "mode": mode,
        "bank_id": bank["bank_id"],
        "bank_path": str(bank_path.resolve()),
        "generation_seed": bank["generation_seed"],
        "order_seed": order_seed,
        "package_count": package_count,
        "samples_per_package": SAMPLES_PER_PACKAGE,
        "sample_count": sample_cursor,
        "control_pose_number": control_number,
        "total_visits": len(campaign),
    }


def write_mission_manifest(output_dir, waypoints, plan_metadata):
    signature, physics = physical_signature()
    manifest = {
        "schema_version": 2,
        "mission_id": Path(output_dir).name,
        **plan_metadata,
        "parameters_signature_sha256": signature,
        "physical_parameters": physics,
        "collection": {
            "dwell_seconds": DWELL_SECONDS,
            "position_tolerance_m": POSITION_TOLERANCE_M,
            "analysis_stabilization_seconds": ANALYSIS_STABILIZATION_SECONDS,
        },
        "poses": [
            {
                "sequence": index,
                "pose_id": waypoint.get(
                    "pose_id",
                    f"{waypoint.get('scenario_id', 'baseline_5')}_{waypoint['pose']:03d}",
                ),
                "measurement_role": waypoint.get("measurement_role", "sample"),
                "package_id": waypoint.get("package_id"),
                "sample_index": waypoint.get("sample_index"),
                "waypoint": waypoint,
            }
            for index, waypoint in enumerate(waypoints, start=1)
        ],
    }
    path = Path(output_dir) / "mission_manifest.json"
    with path.open("w", encoding="utf-8") as target:
        json.dump(manifest, target, indent=2, ensure_ascii=False)
        target.write("\n")
    return path


def save_parameters_snapshot(output_dir):
    source = catenary_parameters_path()
    destination = Path(output_dir) / "tether_parameters_catenary.json"
    shutil.copy2(source, destination)
    return destination


class MissionValidacaoCatenaria(MissionValidacaoPoste):
    """Controlador Offboard existente com alvos calculados pela catenária."""

    def __init__(self, waypoints=None, mission_mode="baseline_5"):
        self.catenary_waypoints = (
            tuple(waypoints) if waypoints is not None else catenary_waypoints()
        )
        self.mission_mode = mission_mode
        super().__init__(
            target_world_positions=[
                waypoint["drone_attachment_world"]
                for waypoint in self.catenary_waypoints
            ],
            node_name="catenary_validation_mission",
            mission_label=f"validação de catenária ({mission_mode})",
        )
        self.support_initial_position = None
        for waypoint in self.catenary_waypoints:
            x, y, z = waypoint["drone_attachment_world"]
            self.get_logger().info(
                f"Visita {waypoint['pose']}: pacote={waypoint.get('package_id')}, "
                f"papel={waypoint.get('measurement_role', 'sample')}, "
                f"inclinação teórica={waypoint['theoretical_endpoint_slope_deg']:.2f}°, "
                f"fixação do cabo=({x:.3f}, {y:.3f}, {z:.3f}) m."
            )

    def timer_callback(self):
        if self.mission_active and not self.returning_home:
            if not self.support_stayed_fixed():
                if self.collector is not None:
                    self.collector.stop_pose_recording()
                self.get_logger().error(
                    "Não foi possível garantir que o poste permaneceu fixo. "
                    "Interrompendo a coleta e solicitando pouso."
                )
                self.request_landing()
                return
        super().timer_callback()

    def support_stayed_fixed(self):
        if self.collector is None:
            self.get_logger().error(
                "Coletor indisponível; não é possível verificar o poste."
            )
            return False

        current = self.collector.support_model_position()
        if current is None:
            self.get_logger().error(
                "Não foi possível obter a posição do modelo 'catenary_post' no Gazebo."
            )
            return False

        if self.support_initial_position is None:
            self.support_initial_position = current
            self.get_logger().info(
                "Referência do poste capturada: "
                f"({current[0]:.3f}, {current[1]:.3f}, {current[2]:.3f}) m."
            )
            return True

        drift = sum(
            (actual - initial) ** 2
            for actual, initial in zip(current, self.support_initial_position)
        ) ** 0.5
        if drift > SUPPORT_DRIFT_TOLERANCE_M:
            self.get_logger().error(
                f"Deslocamento do poste: {drift:.3f} m "
                f"(limite {SUPPORT_DRIFT_TOLERANCE_M:.2f} m)."
            )
            return False
        return True


def main(args=None):
    rclpy.init(args=args)
    mission_node = None
    collector_node = None
    executor = SingleThreadedExecutor()
    try:
        planned_waypoints, plan_metadata = mission_plan_from_environment()
        mission_node = MissionValidacaoCatenaria(
            waypoints=planned_waypoints,
            mission_mode=plan_metadata["mode"],
        )
        collector_node = ColetorValidacao(
            segmented=True,
            support_model_name="catenary_post",
            support_connection_offset=(0.0, 0.0, 0.3515),
        )

        snapshot_path = save_parameters_snapshot(collector_node.output_path)
        manifest_path = write_mission_manifest(
            collector_node.output_path,
            mission_node.catenary_waypoints,
            plan_metadata,
        )
        mission_node.collector = collector_node
        executor.add_node(mission_node)
        executor.add_node(collector_node)
        mission_node.get_logger().info(
            f"Modo '{plan_metadata['mode']}': "
            f"{len(mission_node.catenary_waypoints)} visitas planejadas. "
            f"Parâmetros: {snapshot_path}; manifesto: {manifest_path}; "
            f"coleta: {collector_node.output_path}."
        )
        executor.spin()
    except KeyboardInterrupt:
        if mission_node is not None:
            mission_node.get_logger().info("Missão interrompida pelo usuário.")
    finally:
        executor.shutdown()
        if collector_node is not None:
            collector_node.destroy_node()
        if mission_node is not None:
            mission_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()