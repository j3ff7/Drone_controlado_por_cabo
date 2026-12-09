import csv
import math
import os
import re
import shutil
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode


def next_telemetry_path(directory):
    pattern = re.compile(r"^telemetria_(\d{3})\.csv$")
    numbers = []
    for path in directory.glob("telemetria_*.csv"):
        match = pattern.match(path.name)
        if match:
            numbers.append(int(match.group(1)))
    return directory / f"telemetria_{max(numbers, default=0) + 1:03d}.csv"


class ColetorTelemetriaPoste(Node):
    STARTUP_DELAY_S = 3.0
    POSE_TOPIC = "/world/default/pose/info"
    ANCHOR_TENSION_TOPIC = "/cabo/tensao_ancora"
    TIP_TENSION_TOPIC = "/cabo/tensao_ponta"
    ANGLES_TOPIC = "/angulos_cabo"

    def __init__(self):
        super().__init__("coletor_telemetria_poste")
        self.lock = threading.Lock()
        self.poses = {}
        self.sim_time_s = None
        self.anchor_force = None
        self.anchor_time_s = None
        self.tip_force = None
        self.tip_time_s = None
        self.angles = None
        self.last_written_time_s = None
        self.invalid_angles_warned = False
        self.recording_start_time = time.monotonic() + self.STARTUP_DELAY_S

        output_dir = Path(
            os.environ.get(
                "DRONE_POSTE_OUTPUT_DIR",
                "results/validation_poste",
            )
        ).expanduser()
        output_dir.mkdir(parents=True, exist_ok=True)
        self.output_path = next_telemetry_path(output_dir)
        self.latest_path = output_dir / "telemetria.csv"
        self.file = self.output_path.open(
            "w",
            newline="",
            encoding="utf-8",
        )
        self.writer = csv.writer(self.file)
        self.writer.writerow(self.csv_header())
        self.file.flush()

        self.gz_node = GazeboNode()
        if not self.gz_node.subscribe(
            Pose_V,
            self.POSE_TOPIC,
            self.pose_callback,
        ):
            self.file.close()
            raise RuntimeError(
                f"Não foi possível assinar o tópico Gazebo {self.POSE_TOPIC}."
            )

        self.anchor_subscription = self.create_subscription(
            WrenchStamped,
            self.ANCHOR_TENSION_TOPIC,
            self.anchor_callback,
            10,
        )
        self.tip_subscription = self.create_subscription(
            WrenchStamped,
            self.TIP_TENSION_TOPIC,
            self.tip_callback,
            10,
        )
        self.angles_subscription = self.create_subscription(
            Float64MultiArray,
            self.ANGLES_TOPIC,
            self.angles_callback,
            10,
        )
        self.timer = self.create_timer(0.02, self.write_sample)
        self.get_logger().info(
            f"Aguardando {self.STARTUP_DELAY_S:g} segundos antes de gravar "
            f"a telemetria em {self.output_path}"
        )

    @staticmethod
    def csv_header():
        columns = ["sim_time_s", "anchor_sensor_time_s", "tip_sensor_time_s"]
        for prefix in ("anchor_force", "tip_force"):
            columns.extend(
                f"{prefix}_{axis}_N" for axis in ("x", "y", "z")
            )
            columns.append(f"{prefix}_norm_N")
        columns.extend(
            f"root_segment1_{axis}_rad"
            for axis in ("roll", "pitch", "yaw")
        )
        columns.extend(
            f"root_segment1_q{axis}" for axis in ("x", "y", "z", "w")
        )
        columns.extend(
            f"last_segment_tip_axis{axis}_rad" for axis in (1, 2)
        )
        columns.extend(
            f"poste_connection_{axis}"
            for axis in (
                "x_m",
                "y_m",
                "z_m",
                "qx",
                "qy",
                "qz",
                "qw",
            )
        )
        return columns

    @staticmethod
    def message_time(stamp):
        nanoseconds = (
            stamp.nanosec if hasattr(stamp, "nanosec") else stamp.nsec
        )
        return stamp.sec + nanoseconds * 1e-9

    @staticmethod
    def force_values(message):
        force = message.wrench.force
        vector = (force.x, force.y, force.z)
        return (*vector, math.sqrt(sum(value * value for value in vector)))

    @staticmethod
    def euler_from_quaternion(quaternion):
        x, y, z, w = quaternion
        roll = math.atan2(
            2.0 * (w * x + y * z),
            1.0 - 2.0 * (x * x + y * y),
        )
        sin_pitch = max(
            -1.0,
            min(1.0, 2.0 * (w * y - z * x)),
        )
        pitch = math.asin(sin_pitch)
        yaw = math.atan2(
            2.0 * (w * z + x * y),
            1.0 - 2.0 * (y * y + z * z),
        )
        return roll, pitch, yaw

    @staticmethod
    def multiply_quaternions(first, second):
        x1, y1, z1, w1 = first
        x2, y2, z2, w2 = second
        return (
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        )

    @staticmethod
    def rotate_vector(quaternion, vector):
        x, y, z, w = quaternion
        vx, vy, vz = vector
        tx = 2.0 * (y * vz - z * vy)
        ty = 2.0 * (z * vx - x * vz)
        tz = 2.0 * (x * vy - y * vx)
        return (
            vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx,
        )

    @classmethod
    def compose_poses(cls, parent, child):
        parent_position = parent[:3]
        parent_orientation = parent[3:]
        child_position = cls.rotate_vector(
            parent_orientation,
            child[:3],
        )
        position = tuple(
            parent_position[index] + child_position[index]
            for index in range(3)
        )
        orientation = cls.multiply_quaternions(
            parent_orientation,
            child[3:],
        )
        return (*position, *orientation)

    @staticmethod
    def find_pose(poses, suffix):
        if suffix in poses:
            return poses[suffix]
        for name, pose in poses.items():
            if name.endswith(f"::{suffix}"):
                return pose
        return None

    def pose_callback(self, message):
        poses = {}
        for item in message.pose:
            position = item.position
            orientation = item.orientation
            poses[item.name] = (
                position.x,
                position.y,
                position.z,
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            )
        with self.lock:
            self.poses = poses
            self.sim_time_s = self.message_time(message.header.stamp)

    def anchor_callback(self, message):
        with self.lock:
            self.anchor_force = self.force_values(message)
            self.anchor_time_s = self.message_time(message.header.stamp)

    def tip_callback(self, message):
        with self.lock:
            self.tip_force = self.force_values(message)
            self.tip_time_s = self.message_time(message.header.stamp)

    def angles_callback(self, message):
        if len(message.data) != 6:
            if not self.invalid_angles_warned:
                self.get_logger().warning(
                    "/angulos_cabo deve conter 4 valores do quaternion "
                    "raiz-elo1 e 2 ângulos da junta da ponta."
                )
                self.invalid_angles_warned = True
            return

        quaternion = tuple(message.data[:4])
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm < 1e-12:
            if not self.invalid_angles_warned:
                self.get_logger().warning(
                    "Quaternion inválido recebido em /angulos_cabo."
                )
                self.invalid_angles_warned = True
            return

        quaternion = tuple(value / norm for value in quaternion)
        root_angles = self.euler_from_quaternion(quaternion)
        values = (*root_angles, *quaternion, *message.data[4:6])
        with self.lock:
            self.angles = values

    def write_sample(self):
        if time.monotonic() < self.recording_start_time:
            return

        with self.lock:
            sim_time = self.sim_time_s
            anchor_force = self.anchor_force
            anchor_time = self.anchor_time_s
            tip_force = self.tip_force
            tip_time = self.tip_time_s
            angles = self.angles
            cable_model_pose = self.find_pose(
                self.poses,
                "cabo_dinamico",
            )
            root_link_pose = self.find_pose(
                self.poses,
                "raiz_cabo",
            )
            connection_pose = (
                self.compose_poses(cable_model_pose, root_link_pose)
                if cable_model_pose is not None and root_link_pose is not None
                else None
            )

            if (
                sim_time is None
                or anchor_force is None
                or tip_force is None
                or angles is None
                or connection_pose is None
                or sim_time == self.last_written_time_s
            ):
                return

            self.last_written_time_s = sim_time

        self.writer.writerow(
            [
                sim_time,
                anchor_time,
                tip_time,
                *anchor_force,
                *tip_force,
                *angles,
                *connection_pose,
            ]
        )
        self.file.flush()

    def destroy_node(self):
        self.file.close()
        shutil.copyfile(self.output_path, self.latest_path)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ColetorTelemetriaPoste()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
