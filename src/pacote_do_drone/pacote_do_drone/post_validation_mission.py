"""Offboard mission controller for cable validation poses."""

import math
import time

import rclpy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from pacote_do_drone.validation_collector import ColetorValidacao


POSTE_POSES_XY_WORLD = (
    (0.0, 0.0),
    (-0.2, 0.0),
    (-0.4, 0.0),
    (-0.6, 0.0),
    (-0.2, 0.5),
    (-0.2, -0.5),
)
POSTE_CONNECTION_OFFSET_X_M = 0.2
CONNECTION_HEIGHT_M = 0.96
DRONE_START_CONNECTION_WORLD = (0.0, 0.0, 0.2)
DWELL_SECONDS = 15.0
POSITION_TOLERANCE_M = 0.12
OFFBOARD_PRESTREAM_SECONDS = 1.0
TIMER_PERIOD_S = 0.1


def connection_world_to_local_ned(connection_world, home_local_ned):
    """Convert a Gazebo ENU connection target to PX4 local NED."""
    world_x, world_y, world_z = connection_world
    initial_x, initial_y, initial_z = DRONE_START_CONNECTION_WORLD
    home_north, home_east, home_down = home_local_ned

    return (
        home_north + world_y - initial_y,
        home_east + world_x - initial_x,
        home_down - (world_z - initial_z),
    )


class MissionValidacaoPoste(Node):
    """Fly a sequence of cable-root targets and collect each pose."""

    def __init__(
        self,
        target_world_positions=None,
        node_name="post_validation_mission",
        mission_label="poses de validação",
    ):
        """Create PX4 publishers, subscriptions, and the mission timer."""
        super().__init__(node_name)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_publisher = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            qos,
        )
        self.setpoint_publisher = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            qos,
        )
        self.command_publisher = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos,
        )
        self.position_subscription = self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.position_callback,
            qos,
        )
        self.status_subscription = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v4",
            self.status_callback,
            qos,
        )

        if target_world_positions is None:
            self.connection_targets_world = tuple(
                (
                    post_x + POSTE_CONNECTION_OFFSET_X_M,
                    post_y,
                    CONNECTION_HEIGHT_M,
                )
                for post_x, post_y in POSTE_POSES_XY_WORLD
            )
        else:
            self.connection_targets_world = tuple(
                tuple(float(value) for value in position)
                for position in target_world_positions
            )
        if not self.connection_targets_world:
            raise ValueError("A missão precisa de pelo menos uma pose-alvo.")
        self.mission_label = mission_label
        self.local_position = None
        self.home_local_position = None
        self.home_heading = None
        self.vehicle_status = None
        self.prestream_count = 0
        self.mission_active = False
        self.last_mode_request = 0.0
        self.waypoint_index = 0
        self.arrival_started = None
        self.returning_home = False
        self.landing_requested = False
        self.collector = None

        self.timer = self.create_timer(
            TIMER_PERIOD_S,
            self.timer_callback,
        )
        self.get_logger().info(
            f"Missao pronta: {len(self.connection_targets_world)} "
            f"{self.mission_label}; espera de {DWELL_SECONDS:.0f} s por pose."
        )

    def position_callback(self, message):
        """Track valid local position and capture the starting reference."""
        if not message.xy_valid or not message.z_valid:
            return

        position = (message.x, message.y, message.z)
        if not all(math.isfinite(value) for value in position):
            return
        if not math.isfinite(message.heading):
            return

        self.local_position = position
        if self.home_local_position is None:
            self.home_local_position = position
            self.home_heading = message.heading
            self.get_logger().info(
                "Referencia local NED capturada; aguardando dados válidos "
                "e preparando Offboard."
            )

    def status_callback(self, message):
        """Store the latest PX4 arming and navigation state."""
        self.vehicle_status = message

    def current_target_ned(self):
        """Return the active connection target in local NED coordinates."""
        if self.returning_home:
            return self.home_local_position
        return connection_world_to_local_ned(
            self.connection_targets_world[self.waypoint_index],
            self.home_local_position,
        )

    def publish_offboard_mode(self):
        """Keep PX4 in position-control Offboard mode."""
        message = OffboardControlMode()
        message.position = True
        message.velocity = False
        message.acceleration = False
        message.attitude = False
        message.body_rate = False
        message.timestamp = self.timestamp_us()
        self.offboard_publisher.publish(message)

    def publish_setpoint(self, position):
        """Publish a local NED setpoint using the initial heading."""
        message = TrajectorySetpoint()
        message.position = [float(value) for value in position]
        message.yaw = float(self.home_heading)
        message.timestamp = self.timestamp_us()
        self.setpoint_publisher.publish(message)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Send a PX4 vehicle command."""
        message = VehicleCommand()
        message.command = command
        message.param1 = float(param1)
        message.param2 = float(param2)
        message.target_system = 1
        message.target_component = 1
        message.source_system = 1
        message.source_component = 1
        message.from_external = True
        message.timestamp = self.timestamp_us()
        self.command_publisher.publish(message)

    def timestamp_us(self):
        """Return the ROS clock time in microseconds."""
        return self.get_clock().now().nanoseconds // 1000

    def request_offboard_and_arm(self, now):
        """Request Offboard and arming at most once per second."""
        if now - self.last_mode_request < 1.0:
            return

        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            1.0,
            6.0,
        )
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            1.0,
        )
        self.last_mode_request = now
        self.get_logger().info(
            "Solicitando modo Offboard e armamento do drone."
        )

    def offboard_is_active(self):
        """Check that PX4 is armed and has accepted Offboard mode."""
        return (
            self.vehicle_status is not None
            and self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            and self.vehicle_status.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

    def timer_callback(self):
        """Publish setpoints and advance the mission after stable dwell."""
        if self.landing_requested:
            return
        if self.home_local_position is None or self.local_position is None:
            return

        self.publish_offboard_mode()
        self.publish_setpoint(self.current_target_ned())

        if not self.mission_active:
            self.prestream_count += 1
            if (
                self.prestream_count * TIMER_PERIOD_S
                < OFFBOARD_PRESTREAM_SECONDS
            ):
                return

            if self.offboard_is_active():
                self.mission_active = True
                self.get_logger().info(
                    "Offboard ativo. Indo para a pose 1."
                )
            else:
                self.request_offboard_and_arm(time.monotonic())
            return

        self.update_waypoint_progress(time.monotonic())

    def update_waypoint_progress(self, now):
        """Track arrival and dwell time at the active target."""
        target = self.current_target_ned()
        error = math.sqrt(
            sum(
                (actual - desired) ** 2
                for actual, desired in zip(self.local_position, target)
            )
        )
        if error > POSITION_TOLERANCE_M:
            if self.arrival_started is not None:
                if self.collector is not None:
                    self.collector.stop_pose_recording()
                self.get_logger().info(
                    "Drone saiu da tolerancia; reiniciando a espera."
                )
            self.arrival_started = None
            return

        if self.arrival_started is None:
            if self.returning_home:
                self.get_logger().info(
                    "Retorno ao ponto inicial concluido; iniciando pouso."
                )
                self.request_landing()
                return

            self.arrival_started = now
            if self.collector is not None:
                self.collector.start_pose_recording(self.waypoint_index)
            self.get_logger().info(
                f"Pose {self.waypoint_index + 1} alcancada; "
                f"mantendo por {DWELL_SECONDS:.0f} segundos."
            )
            return

        if now - self.arrival_started < DWELL_SECONDS:
            return

        if self.collector is not None:
            self.collector.stop_pose_recording()
        self.arrival_started = None
        if self.returning_home:
            self.request_landing()
            return

        self.waypoint_index += 1
        if self.waypoint_index == len(self.connection_targets_world):
            self.returning_home = True
            self.get_logger().info(
                f"{len(self.connection_targets_world)} poses concluídas; "
                "retornando ao ponto inicial."
            )
            return

        self.get_logger().info(
            f"Indo para a pose {self.waypoint_index + 1}."
        )

    def request_landing(self):
        """Switch PX4 to land at the current position after the mission."""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.landing_requested = True
        self.timer.cancel()
        self.get_logger().info(
            "Pouso solicitado ao PX4; encerrando o controle Offboard."
        )
        self.shutdown_timer = self.create_timer(
            2.0,
            self.shutdown_after_landing_command,
        )

    def shutdown_after_landing_command(self):
        """Stop the ROS node after PX4 receives the landing request."""
        self.shutdown_timer.cancel()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    """Run the mission and collect its validation telemetry to CSV."""
    rclpy.init(args=args)
    mission_node = None
    collector_node = None
    executor = SingleThreadedExecutor()
    try:
        mission_node = MissionValidacaoPoste()
        collector_node = ColetorValidacao(segmented=True)
        mission_node.collector = collector_node
        executor.add_node(mission_node)
        executor.add_node(collector_node)
        mission_node.get_logger().info(
            f"Coleta CSV por pose em {collector_node.output_path}"
        )
        executor.spin()
    except KeyboardInterrupt:
        if mission_node is not None:
            mission_node.get_logger().info(
                "Missao interrompida pelo usuario."
            )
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
