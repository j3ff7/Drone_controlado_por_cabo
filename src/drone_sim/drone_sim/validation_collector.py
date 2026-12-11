import csv
import json
import math
import os
import re
import shutil
import threading
from pathlib import Path
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from tf2_msgs.msg import TFMessage


def next_telemetry_path(directory):
    pattern = re.compile(r"^telemetry_(\d{3})\.csv$")
    numbers = []
    for path in directory.glob("telemetry_*.csv"):
        match = pattern.match(path.name)
        if match:
            numbers.append(int(match.group(1)))
    number = max(numbers, default=0) + 1
    return directory / f"telemetry_{number:03d}.csv"


def next_mission_directory(directory):
    pattern = re.compile(r"^mission_(\d{3})$")
    numbers = [
        int(match.group(1))
        for path in directory.glob("mission_*")
        if (match := pattern.match(path.name))
    ]
    number = max(numbers, default=0) + 1
    run_directory = directory / f"mission_{number:03d}"
    run_directory.mkdir()
    return run_directory


class ValidationCollector(Node):
    """Record simulation poses and forces to CSV."""

    POSE_TOPIC = "/world/default/pose/info"
    TENSION_ANCHOR_TOPIC = "/tether/root_wrench"
    TENSION_TIP_TOPIC = "/tether/tip_wrench"
    def __init__(
        self,
        segmented=False,
        support_model_name="rover_mecanum_1",
        support_connection_offset=(0.0, 0.0, 0.0515),
    ):
        super().__init__("validation_collector")

        self.support_model_name = support_model_name
        self.support_connection_offset = tuple(support_connection_offset)
        self.lock = threading.Lock()
        self.poses = {}
        self.orientations = {}
        self.pose_time_s = None
        self.tension_anchor = None
        self.tension_tip = None
        self.anchor_sensor_time_s = None
        self.anchor_force_frame_id = ""
        self.tip_sensor_time_s = None
        self.tip_force_frame_id = ""
        self.last_written_pose_time_s = None
        self.segmented = segmented
        self.file = None
        self.writer = None
        self.active_pose = None
        self.pose_visits = {}

        configured_output = os.environ.get("DRONE_VALIDATION_OUTPUT")
        if segmented:
            output_directory = (
                Path(configured_output).expanduser().parent
                if configured_output
                else Path("results/validation")
            )
            output_directory.mkdir(parents=True, exist_ok=True)
            self.run_directory = next_mission_directory(output_directory)
            self.output_path = self.run_directory
            self.latest_path = None
        elif configured_output:
            self.output_path = Path(configured_output).expanduser()
            self.run_directory = None
            self.latest_path = None
        else:
            directory = Path("results/validation")
            directory.mkdir(parents=True, exist_ok=True)
            self.output_path = next_telemetry_path(directory)
            self.run_directory = None
            self.latest_path = directory / "telemetry.csv"

        if not self.segmented:
            self.output_path.parent.mkdir(parents=True, exist_ok=True)
            self.file = self.output_path.open(
                "w",
                newline="",
                encoding="utf-8",
            )
            self.writer = csv.writer(self.file)
            self.writer.writerow(self.csv_header())
            self.file.flush()

        if os.environ.get("ROS_DISTRO") == "humble":
            self.pose_subscription = self.create_subscription(
                TFMessage, self.POSE_TOPIC, self.ros_pose_callback, 10,
            )
        else:
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GazeboNode

            self.gz_node = GazeboNode()
            if not self.gz_node.subscribe(Pose_V, self.POSE_TOPIC, self.pose_callback):
                raise RuntimeError(f"Could not subscribe to {self.POSE_TOPIC}.")

        self.anchor_subscription = self.create_subscription(
            WrenchStamped,
            self.TENSION_ANCHOR_TOPIC,
            self.anchor_callback,
            10,
        )
        self.tip_subscription = self.create_subscription(
            WrenchStamped,
            self.TENSION_TIP_TOPIC,
            self.tip_callback,
            10,
        )
        self.timer = self.create_timer(0.02, self.write_sample)

        if self.segmented:
            self.get_logger().info(
                f"Per-pose CSV files will be saved in {self.output_path}"
            )
        else:
            self.get_logger().info(
                f"Recording validation data to {self.output_path}"
            )

    def start_pose_recording(self, pose_index):
        """Open a new CSV for one visit to a mission pose."""
        if not self.segmented:
            raise RuntimeError(
                "Segmented recording is disabled for this collector."
            )
        if self.file is not None:
            self.stop_pose_recording()

        visit = self.pose_visits.get(pose_index, 0) + 1
        self.pose_visits[pose_index] = visit
        filename = (
            f"pose_{pose_index + 1:02d}.csv"
            if visit == 1
            else f"pose_{pose_index + 1:02d}_visit_{visit:02d}.csv"
        )
        self.active_pose = pose_index
        file_path = self.run_directory / filename
        self.file = file_path.open(
            "w",
            newline="",
            encoding="utf-8",
        )
        self.writer = csv.writer(self.file)
        self.writer.writerow(self.csv_header())
        self.file.flush()
        self.get_logger().info(
            f"Recording CSV for pose {pose_index + 1}: {file_path}"
        )

    def stop_pose_recording(self):
        """Flush and close the CSV for the active mission pose."""
        if self.file is None:
            return
        self.file.flush()
        self.file.close()
        self.file = None
        self.writer = None
        if self.active_pose is not None:
            self.get_logger().info(
                f"CSV for pose {self.active_pose + 1} saved."
            )
        self.active_pose = None

    @staticmethod
    def csv_header():
        columns = [
            "time_s",
            "anchor_sensor_time_s",
            "anchor_force_frame_id",
            "tip_sensor_time_s",
            "tip_force_frame_id",
            "tether_length_m",
            "alpha_d_rad",
            "beta_d_rad",
            "root_segment1_roll_rad",
            "root_segment1_pitch_rad",
            "root_segment1_yaw_rad",
            "root_segment1_qx",
            "root_segment1_qy",
            "root_segment1_qz",
            "root_segment1_qw",
            "alpha_p_rad",
            "beta_p_rad",
            "cable_points_json",
        ]
        for prefix in ("drone_pose", "support_pose"):
            columns.extend(
                f"{prefix}_{axis}" for axis in ("x", "y", "z")
            )
        for prefix in ("cable_root", "cable_tip", "support_connection"):
            columns.extend(
                f"{prefix}_{axis}" for axis in ("x", "y", "z")
            )
        for prefix in ("anchor_force", "tip_force"):
            columns.extend(
                f"{prefix}_{axis}" for axis in ("x", "y", "z")
            )
            columns.append(f"{prefix}_norm")
        return columns

    @staticmethod
    def pose_values(pose):
        return (
            pose.position.x,
            pose.position.y,
            pose.position.z,
        )

    @staticmethod
    def orientation_values(pose):
        return (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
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

    @staticmethod
    def quaternion_conjugate(quaternion):
        x, y, z, w = quaternion
        return -x, -y, -z, w

    @staticmethod
    def quaternion_multiply(first, second):
        x1, y1, z1, w1 = first
        x2, y2, z2, w2 = second
        return (
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        )

    @staticmethod
    def euler_from_quaternion(quaternion):
        x, y, z, w = quaternion
        roll = math.atan2(
            2.0 * (w * x + y * z),
            1.0 - 2.0 * (x * x + y * y),
        )
        sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        pitch = math.asin(sin_pitch)
        yaw = math.atan2(
            2.0 * (w * z + x * y),
            1.0 - 2.0 * (y * y + z * z),
        )
        return roll, pitch, yaw

    @staticmethod
    def force_values(message):
        force = message.wrench.force
        norm = (force.x**2 + force.y**2 + force.z**2) ** 0.5
        return force.x, force.y, force.z, norm

    @staticmethod
    def tangent_angles(origin, target):
        dx = target[0] - origin[0]
        dy = target[1] - origin[1]
        dz = target[2] - origin[2]
        horizontal_distance = math.hypot(dx, dy)

        return (
            math.atan2(dy, dx),
            math.atan2(dz, horizontal_distance),
        )

    @staticmethod
    def message_time(message):
        stamp = message.header.stamp
        # Gazebo transport messages expose `nsec`; ROS messages usually use
        # `nanosec`. Accept both so the collector works with either type.
        nanoseconds = (
            stamp.nanosec if hasattr(stamp, "nanosec") else stamp.nsec
        )
        return stamp.sec + nanoseconds * 1e-9

    def ros_pose_callback(self, message):
        named = [item for item in message.transforms if item.child_frame_id]
        if named:
            self.pose_callback(SimpleNamespace(
                header=named[0].header,
                pose=[
                    SimpleNamespace(
                        name=item.child_frame_id,
                        position=item.transform.translation,
                        orientation=item.transform.rotation,
                    )
                    for item in named
                ],
            ))

    def pose_callback(self, message):
        with self.lock:
            self.pose_time_s = self.message_time(message)
            for pose in message.pose:
                self.orientations[pose.name] = self.orientation_values(pose)
                if pose.name == "base_link":
                    self.poses[
                        f"{self.support_model_name}::base_link"
                    ] = self.pose_values(pose)
                    self.orientations[
                        f"{self.support_model_name}::base_link"
                    ] = self.orientation_values(pose)
                else:
                    self.poses[pose.name] = self.pose_values(pose)

            support = self.find_pose(self.support_model_name)
            support_base = self.find_model_link(
                self.poses,
                self.support_model_name,
                "base_link",
            )
            if support is not None and support_base is not None:
                base_orientation = self.find_model_link(
                    self.orientations,
                    self.support_model_name,
                    "base_link",
                )
                if base_orientation is None:
                    return
                offset = self.rotate_vector(
                    base_orientation,
                    self.support_connection_offset,
                )
                self.poses["support_connection"] = tuple(
                    model_axis + link_axis + offset_axis
                    for model_axis, link_axis, offset_axis in zip(
                        support,
                        support_base,
                        offset,
                    )
                )

    def anchor_callback(self, message):
        with self.lock:
            self.tension_anchor = self.force_values(message)
            self.anchor_sensor_time_s = self.message_time(message)
            self.anchor_force_frame_id = message.header.frame_id

    def tip_callback(self, message):
        with self.lock:
            self.tension_tip = self.force_values(message)
            self.tip_sensor_time_s = self.message_time(message)
            self.tip_force_frame_id = message.header.frame_id

    def find_pose(self, suffix):
        if suffix.endswith("::base_link") and suffix.startswith(
            f"{self.support_model_name}::"
        ):
            return self.poses.get("support_connection")

        for name, values in self.poses.items():
            if name == suffix or name.endswith(f"::{suffix}"):
                return values
        return None

    def find_orientation(self, suffix):
        for name, orientation in self.orientations.items():
            if name == suffix or name.endswith(f"::{suffix}"):
                return orientation
        return None

    @staticmethod
    def find_model_link(values_by_name, model_name, link_name):
        """Find a model link pose despite optional world scope prefixes."""
        scoped_name = f"{model_name}::{link_name}"
        for name, value in values_by_name.items():
            if name == scoped_name or name.endswith(f"::{scoped_name}"):
                return value
        return values_by_name.get(scoped_name)

    def support_model_position(self):
        with self.lock:
            return self.find_pose(self.support_model_name)

    def rover_model_position(self):
        """Backward-compatible name for callers tracking a rover support."""
        return self.support_model_position()

    def cable_points(self):
        points = [self.poses.get("tether_root")]
        segment_number = 1

        while True:
            point = self.poses.get(f"segment_{segment_number}")
            if point is None:
                break
            points.append(point)
            segment_number += 1

        points.append(self.poses.get("tether_tip"))
        if any(point is None for point in points):
            return None
        return points

    def write_sample(self):
        if self.writer is None:
            return
        with self.lock:
            root = self.find_pose("tether_root")
            tip = self.find_pose("tether_tip")
            root_orientation = self.find_orientation("tether_root")
            segment1_orientation = self.find_orientation("segment_1")
            drone = self.find_pose("x500_tethered")
            drone_orientation = self.find_orientation("x500_tethered")
            support_model = self.find_pose(self.support_model_name)
            support = self.poses.get("support_connection")
            anchor = self.tension_anchor
            tension_tip = self.tension_tip
            sample_time_s = self.pose_time_s
            anchor_time_s = self.anchor_sensor_time_s
            anchor_frame_id = self.anchor_force_frame_id
            tip_time_s = self.tip_sensor_time_s
            tip_frame_id = self.tip_force_frame_id
            points = self.cable_points()

        if None in (
            root,
            tip,
            drone,
            drone_orientation,
            support_model,
            support,
            anchor,
            tension_tip,
            sample_time_s,
            anchor_time_s,
            tip_time_s,
            points,
            root_orientation,
            segment1_orientation,
        ):
            return
        if (
            self.last_written_pose_time_s is not None
            and sample_time_s <= self.last_written_pose_time_s
        ):
            return

        # Gazebo Pose_V reports cable links in the x500_tethered model frame.
        # Convert the polyline to world coordinates before comparing it with
        # the fixed support and the theoretical catenary.
        points_world = [
            tuple(
                origin_axis + offset_axis
                for origin_axis, offset_axis in zip(
                    drone,
                    self.rotate_vector(drone_orientation, point),
                )
            )
            for point in points
        ]
        root_world = points_world[0]
        tip_world = points_world[-1]

        tether_length = sum(
            math.dist(first, second)
            for first, second in zip(points_world, points_world[1:])
        )
        # The root and segment_1 origins coincide at their joint pivot.
        # Measure the first segment along its physical span instead.
        if len(points) < 3:
            return
        alpha_d, beta_d = self.tangent_angles(
            points_world[1], points_world[2]
        )
        alpha_p, beta_p = self.tangent_angles(
            points_world[-1], points_world[-2]
        )

        relative_orientation = self.quaternion_multiply(
            self.quaternion_conjugate(root_orientation),
            segment1_orientation,
        )
        norm = math.sqrt(sum(value * value for value in relative_orientation))
        if norm < 1e-12:
            return
        relative_orientation = tuple(
            value / norm for value in relative_orientation
        )
        root_segment1_euler = self.euler_from_quaternion(
            relative_orientation
        )

        self.writer.writerow(
            [
                sample_time_s,
                anchor_time_s,
                anchor_frame_id,
                tip_time_s,
                tip_frame_id,
                tether_length,
                alpha_d,
                beta_d,
                *root_segment1_euler,
                *relative_orientation,
                alpha_p,
                beta_p,
                json.dumps(points_world, separators=(",", ":")),
                *drone,
                *support_model,
                *root_world,
                *tip_world,
                *support,
                *anchor,
                *tension_tip,
            ]
        )
        self.last_written_pose_time_s = sample_time_s
        self.file.flush()

    def destroy_node(self):
        self.stop_pose_recording()
        if self.file is not None:
            self.file.close()
        if self.latest_path is not None:
            shutil.copyfile(self.output_path, self.latest_path)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ValidationCollector(
        support_model_name="catenary_post",
        support_connection_offset=(0.0, 0.0, 0.1515),
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
