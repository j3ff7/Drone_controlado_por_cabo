"""Publish virtual angle measurements from the local geometry of either cable end."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Vector3Stamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage

from drone_sim.tether_angle_geometry import (
    BASIS, Pose, add_scaled, angles_deg, measure_direction, mount_rotation,
    normalize, rotate,
)


def pose_from_transform(transform):
    position, rotation = transform.translation, transform.rotation
    return Pose(
        (position.x, position.y, position.z),
        normalize((rotation.x, rotation.y, rotation.z, rotation.w)),
    )


def resolve_pose(poses, model, link=None, last_segment_prefix=None):
    """Resolve model poses in world and links relative to their owning model."""
    model_pose = poses[model]
    if last_segment_prefix is not None:
        def segment_number(name):
            model_scope, _, leaf = name.rpartition("::")
            if model_scope and model_scope != model:
                return -1
            suffix = leaf.removeprefix(last_segment_prefix)
            if leaf.startswith(last_segment_prefix) and suffix.isdecimal():
                return int(suffix)
            return -1

        scoped_links = [name for name in poses if name.startswith(f"{model}::")]
        candidates = [name for name in scoped_links if segment_number(name) >= 0]
        candidate = max(candidates or poses, key=segment_number)
        if segment_number(candidate) < 0:
            raise KeyError(last_segment_prefix)
        link = candidate.rsplit("::", 1)[-1]
    if link is None:
        return model_pose
    # Garden uses unscoped names. Only accept them when they are unique.
    relative_pose = poses.get(f"{model}::{link}") or poses[link]
    return model_pose.compose(relative_pose)


class AngleSensor:
    """One mount and one oriented span, independent of the other endpoint."""

    def __init__(self, node, config):
        self.name = config["name"]
        self.frame = config["frame_id"]
        self.mount = config["mount"]
        self.offset = Pose(
            tuple(config["mount_xyz_m"]), mount_rotation(config["mount_rpy_deg"]),
        )
        self.start = config["direction_from"]
        self.end = config["direction_to"]
        self.publishers = {
            name: node.create_publisher(
                Vector3Stamped, f"/tether/{self.name}/{name}", qos_profile_sensor_data,
            )
            for name in ("direction_sensor", "direction_world", "angles_sensor_deg",
                         "angles_world_deg")
        }

    def update(self, poses, stamp, world_frame):
        mount = resolve_pose(poses, **self.mount).compose(self.offset)
        start = resolve_pose(poses, **self.start).position
        end = resolve_pose(poses, **self.end).position
        world, local = measure_direction(mount, start, end)
        for key, values, frame in (
            ("direction_sensor", local, self.frame),
            ("direction_world", world, world_frame),
            ("angles_sensor_deg", (*angles_deg(local), 0.0), self.frame),
            ("angles_world_deg", (*angles_deg(world), 0.0), world_frame),
        ):
            message = Vector3Stamped()
            message.header.stamp = stamp
            message.header.frame_id = frame
            message.vector.x, message.vector.y, message.vector.z = values
            self.publishers[key].publish(message)
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = world_frame
        transform.child_frame_id = self.frame
        translation, rotation = transform.transform.translation, transform.transform.rotation
        translation.x, translation.y, translation.z = mount.position
        rotation.x, rotation.y, rotation.z, rotation.w = mount.rotation
        return transform, mount, world


def line_marker(namespace, marker_id, color, points):
    vertices = " ".join(f"point {{ x: {x} y: {y} z: {z} }}" for x, y, z in points)
    r, g, b = color
    rgba = f"r: {r} g: {g} b: {b} a: 1"
    return (
        f"marker {{ ns: {json.dumps(namespace)} id: {marker_id} type: LINE_LIST "
        f"lifetime {{ sec: 2 }} material {{ ambient {{ {rgba} }} diffuse {{ {rgba} }} }} "
        f"{vertices} }}"
    )


def sensor_markers(namespace, mount, direction, axis_length, arrow_length):
    origin = mount.position
    for i, (axis, color) in enumerate(zip(BASIS, BASIS), start=1):
        end = add_scaled(origin, rotate(mount.rotation, axis), axis_length)
        yield line_marker(namespace, i, color, (origin, end))

    # Arrowhead lies in a plane containing the cable direction.
    axis = min(BASIS, key=lambda basis: abs(sum(a * b for a, b in zip(basis, direction))))
    perpendicular = normalize(add_scaled(
        axis, direction, -sum(a * b for a, b in zip(axis, direction)),
    ))
    tip = add_scaled(origin, direction, arrow_length)
    notch = add_scaled(tip, direction, -0.22 * arrow_length)
    left = add_scaled(notch, perpendicular, 0.10 * arrow_length)
    right = add_scaled(notch, perpendicular, -0.10 * arrow_length)
    yield line_marker(namespace, 4, (1.0, 0.85, 0.1), (origin, tip, left, tip, right, tip))


class AngleSensorNode(Node):
    def __init__(self, config, draw_markers):
        super().__init__("tether_angle_sensor")
        self.sensors = [AngleSensor(self, item) for item in config["sensors"]]
        self.world_frame = config["world_frame"]
        self.axis_length = config["axis_length_m"]
        self.arrow_length = config["arrow_length_m"]
        self.marker_enabled = draw_markers
        self.marker_process = None
        self.markers = ""
        self.last_sample_ns = None
        self.tf = self.create_publisher(TFMessage, "/tf", 10)
        self.create_subscription(
            TFMessage, config["pose_topic"], self.on_poses, qos_profile_sensor_data,
        )
        if draw_markers:
            self.create_timer(0.125, self.draw_markers)

    def on_poses(self, message):
        if not message.transforms:
            return
        stamp = message.transforms[0].header.stamp
        sample_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.last_sample_ns is not None:
            elapsed = sample_ns - self.last_sample_ns
            if 0 <= elapsed < 20_000_000:
                return
        poses, ambiguous = {}, set()
        for transform in message.transforms:
            name = transform.child_frame_id
            if not name:
                continue
            if name in poses:
                ambiguous.add(name)
            try:
                poses[name] = pose_from_transform(transform.transform)
            except ValueError:
                continue
        for name in ambiguous:
            poses.pop(name, None)

        transforms, markers = [], []
        for sensor in self.sensors:
            try:
                transform, mount, world = sensor.update(poses, stamp, self.world_frame)
            except (KeyError, ValueError) as error:
                self.get_logger().warning(
                    f"Waiting for a valid span and mount for {sensor.name}: {error}",
                    throttle_duration_sec=5.0,
                )
                continue
            transforms.append(transform)
            if self.marker_enabled:
                markers.extend(sensor_markers(
                    sensor.frame, mount, world, self.axis_length, self.arrow_length,
                ))
        if transforms:
            self.tf.publish(TFMessage(transforms=transforms))
            self.last_sample_ns = sample_ns
        self.markers = " ".join(markers)

    def draw_markers(self):
        if not self.markers or (self.marker_process and self.marker_process.poll() is None):
            return
        command = ["gz", "service"]
        if os.environ.get("ROS_DISTRO") == "humble":
            command += ["--force-version", "12"]
        # Do not block pose processing while the Gazebo GUI starts or renders.
        self.marker_process = subprocess.Popen(
            command + [
                "-s", "/marker_array", "--reqtype", "gz.msgs.Marker_V",
                "--reptype", "gz.msgs.Boolean", "--timeout", "200",
                "--req", self.markers,
            ],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

    def destroy_node(self):
        if self.marker_process and self.marker_process.poll() is None:
            self.marker_process.terminate()
            try:
                self.marker_process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.marker_process.kill()
                self.marker_process.wait()
        super().destroy_node()


def main():
    default = Path(get_package_share_directory("drone_sim")) / "parameters/tether_angle_sensors.json"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=default)
    parser.add_argument("--markers", action="store_true", help="Draw sensor frames in Gazebo.")
    args, ros_args = parser.parse_known_args()
    config = json.loads(args.config.read_text())
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = None
    try:
        node = AngleSensorNode(config, args.markers)
        while not stopped and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.25)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
