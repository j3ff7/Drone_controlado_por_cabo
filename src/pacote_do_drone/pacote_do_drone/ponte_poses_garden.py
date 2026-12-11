"""Publish Garden's named Pose_V entries as ROS 2 transforms."""

import json
import signal
import subprocess

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage


POSE_TOPIC = "/world/default/pose/info"


def converter_poses(message):
    # The stock Garden bridge reads the per-pose header, but SceneBroadcaster
    # puts the timestamp on the enclosing Pose_V and names in pose.name.
    stamp = message.get("header", {}).get("stamp", {})
    result = TFMessage()
    for pose in message.get("pose", []):
        name = pose.get("name")
        if not name:
            continue
        transform = TransformStamped()
        transform.header.stamp.sec = int(stamp.get("sec", 0))
        transform.header.stamp.nanosec = int(stamp.get("nsec", 0))
        transform.child_frame_id = name
        position = pose.get("position", {})
        orientation = pose.get("orientation", {})
        for axis in "xyz":
            setattr(transform.transform.translation, axis, float(position.get(axis, 0)))
        for axis in "xyzw":
            setattr(transform.transform.rotation, axis, float(orientation.get(axis, 0)))
        result.transforms.append(transform)
    return result


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = Node("ponte_poses_garden")
    try:
        publisher = node.create_publisher(TFMessage, POSE_TOPIC, 10)
        with subprocess.Popen(
            ["gz", "topic", "--force-version", "12", "-e", "-t", POSE_TOPIC,
             "--json-output"],
            stdout=subprocess.PIPE, text=True,
        ) as gazebo:
            try:
                for line in gazebo.stdout:
                    if not rclpy.ok():
                        return
                    if line.strip():
                        publisher.publish(converter_poses(json.loads(line)))
                if rclpy.ok():
                    raise RuntimeError(f"Leitura de poses encerrou: {gazebo.wait()}")
            finally:
                if gazebo.poll() is None:
                    gazebo.terminate()
                    try:
                        gazebo.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        gazebo.kill()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
