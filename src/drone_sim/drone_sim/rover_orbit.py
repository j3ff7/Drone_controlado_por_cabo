"""Track rover test trajectories using Gazebo ground truth."""

import csv
import math
from pathlib import Path
import signal
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage


POSE_TOPIC = "/world/rover_orbit/pose/info"
CMD_TOPIC = "/model/orbit_rover/cmd_vel"
NEAR_TAUT_TARGETS = (2.30, 2.42, 2.44)
FLOOR_CONTACT_TARGETS = (2.30, 2.00, 1.80, 1.70, 1.60, 1.70, 1.80, 2.00, 2.30)
RADIAL_TARGETS = {"near_taut": NEAR_TAUT_TARGETS, "floor_contact": FLOOR_CONTACT_TARGETS}
RADIAL_HOLD_S = 8.0
RADIAL_TOLERANCE_M = 0.001
ELLIPSE_MINOR_M = 1.95
ELLIPSE_YAW_AMPLITUDE = math.radians(60.0)
ELLIPSE_DURATION_S = 80.0
ELLIPSE_RAMP_S = 4.0
ELLIPSE_SETTLE_S = 3.0


def wrap(angle):
    """Return the shortest signed angular displacement."""
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_reference(bearing, heading_mode):
    return wrap(bearing + math.pi / 2) if heading_mode == "tangent" else 0.0


def orbit_velocity(x, y, yaw, radius, speed, heading_mode="fixed"):
    """Combine radial feedback and CCW feedforward, then rotate into the body."""
    distance = math.hypot(x, y)
    if distance < 1e-6:
        return (0.0, 0.0, 0.0)
    radial = max(-speed, min(speed, 2.0 * (radius - distance)))
    ux, uy = x / distance, y / distance
    world_x, world_y = radial * ux - speed * uy, radial * uy + speed * ux
    c, s = math.cos(yaw), math.sin(yaw)
    reference = heading_reference(math.atan2(y, x), heading_mode)
    feedforward = speed / distance if heading_mode == "tangent" else 0.0
    return (
        c * world_x + s * world_y,
        -s * world_x + c * world_y,
        max(-0.5, min(0.5, feedforward + 2.5 * wrap(reference - yaw))),
    )


def ellipse_reference(elapsed, major):
    """Return phase, pose and feedforward twist in anchor/world axes."""
    t = min(max(0.0, elapsed), ELLIPSE_DURATION_S)
    ramp = ELLIPSE_RAMP_S
    remaining = ELLIPSE_DURATION_S - t
    rate = math.tau / (ELLIPSE_DURATION_S - ramp)
    if t < ramp:
        phase, omega = rate * t*t / (2*ramp), rate * t/ramp
    elif remaining < ramp:
        phase = math.tau - rate * remaining*remaining / (2*ramp)
        omega = rate * remaining/ramp
    else:
        phase, omega = rate * (t - ramp/2), rate
    c, s = math.cos(phase), math.sin(phase)
    return (
        phase, major*c, ELLIPSE_MINOR_M*s, ELLIPSE_YAW_AMPLITUDE*s,
        -major*s*omega, ELLIPSE_MINOR_M*c*omega, ELLIPSE_YAW_AMPLITUDE*c*omega,
    )


def ellipse_velocity(x, y, yaw, reference, speed):
    """Combine feedforward and bounded feedback, then rotate translation to body."""
    _, ref_x, ref_y, ref_yaw, vx, vy, yaw_rate = reference
    vx += 1.5 * (ref_x - x)
    vy += 1.5 * (ref_y - y)
    scale = min(1.0, speed / max(1e-9, math.hypot(vx, vy)))
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        scale*(c*vx + s*vy), scale*(-s*vx + c*vy),
        max(-0.5, min(0.5, yaw_rate + 2.5*wrap(ref_yaw - yaw))),
    )


class RoverOrbit(Node):
    def __init__(self):
        super().__init__("rover_orbit")
        self.radius = self.declare_parameter("radius_m", 2.30).value
        self.speed = self.declare_parameter("speed_mps", 0.25).value
        self.laps = self.declare_parameter("laps", 1).value
        self.settle_s = self.declare_parameter("settle_s", 1.0).value
        self.heading_mode = self.declare_parameter("heading_mode", "fixed").value
        self.motion_mode = self.declare_parameter("motion_mode", "orbit").value
        self.radial_targets = RADIAL_TARGETS.get(self.motion_mode)
        if self.motion_mode not in ("orbit", "ellipse", *RADIAL_TARGETS):
            raise ValueError("Use motion_mode=orbit, near_taut, floor_contact or ellipse.")
        if self.radial_targets and self.heading_mode != "fixed":
            raise ValueError("Radial tests require fixed heading.")
        if self.heading_mode not in ("fixed", "tangent"):
            raise ValueError("Use heading_mode=fixed or heading_mode=tangent.")
        if not (math.isfinite(self.radius) and self.radius >= 0.5
                and math.isfinite(self.speed) and 0 < self.speed <= 0.5
                and self.laps >= 1 and math.isfinite(self.settle_s) and self.settle_s >= 1.0):
            raise ValueError("Use radius_m >= 0.5, 0 < speed_mps <= 0.5, laps >= 1, settle_s >= 1.")

        self.command = self.create_publisher(Twist, CMD_TOPIC, 10)
        self.create_subscription(TFMessage, POSE_TOPIC, self.on_poses, qos_profile_sensor_data)
        self.create_timer(0.2, self.watch_pose)
        self.last_wall = None
        self.first_stamp = self.last_stamp = None
        self.previous_bearing = None
        self.motion_start = None
        self.progress = 0.0
        self.max_radial_error = self.max_heading_error = 0.0
        self.completed = False
        self.radial_index = 0
        self.hold_since = None
        output = self.declare_parameter("csv_path", "").value
        self.file = self.writer = None
        if output:
            path = Path(output).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self.file = path.open("w", newline="", buffering=1)
            self.writer = csv.writer(self.file)
            self.writer.writerow((
                "sim_s", "x_m", "y_m", "yaw_deg", "radius_m", "radius_error_m",
                "progress_deg", "cmd_body_x_mps", "cmd_body_y_mps", "cmd_yaw_rad_s",
                "yaw_ref_deg", "yaw_error_deg",
                "sim_time_ns", "radial_target_m", "radial_hold_s", "radial_visit",
                "ref_x_m", "ref_y_m", "test_complete",
            ))
        self.get_logger().info("Waiting for the rover and anchor poses from Gazebo.")

    def watch_pose(self):
        if self.last_wall is None or time.monotonic() - self.last_wall > 0.5:
            self.command.publish(Twist())

    def radial_step(self, x, y, yaw, stamp):
        target = self.radial_targets[self.radial_index]
        if math.hypot(x, y) >= 2.45:
            self.get_logger().error("Radial guard reached 2.45 m; stopping the rover.")
            self.completed = True
            return (0.0, 0.0, 0.0), target, -1.0
        dx = target - x
        if math.hypot(dx, y) <= RADIAL_TOLERANCE_M and abs(yaw) < math.radians(0.25):
            if self.hold_since is None:
                self.hold_since = stamp
                self.get_logger().info(f"Holding at {target:.2f} m for {RADIAL_HOLD_S:g} s.")
            held = stamp - self.hold_since
            if held >= RADIAL_HOLD_S:
                self.radial_index += 1
                self.hold_since = None
                if self.radial_index == len(self.radial_targets):
                    self.completed = True
                    self.get_logger().info(f"{self.motion_mode} test complete: all holds recorded.")
            return (0.0, 0.0, 0.0), target, held
        self.hold_since = None
        vx = max(-self.speed, min(self.speed, 1.5 * dx))
        vy = max(-self.speed, min(self.speed, -1.5 * y))
        c, s = math.cos(yaw), math.sin(yaw)
        return (c*vx + s*vy, -s*vx + c*vy, max(-0.5, min(0.5, -2.5*yaw))), target, -1.0

    def on_poses(self, message):
        poses = {item.child_frame_id: item for item in message.transforms}
        if self.completed or not {"orbit_rover", "orbit_anchor"} <= poses.keys():
            return
        rover = poses["orbit_rover"]
        stamp = rover.header.stamp.sec + rover.header.stamp.nanosec * 1e-9
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.command.publish(Twist())
            self.get_logger().warning("Simulation time reset; relaunch to start a new orbit.")
            self.completed = True
            return
        if self.last_stamp is not None and stamp - self.last_stamp < 0.049:
            return
        self.last_stamp = stamp
        self.last_wall = time.monotonic()
        if self.first_stamp is None:
            self.first_stamp = stamp
        elapsed = stamp - self.first_stamp

        position = rover.transform.translation
        anchor = poses["orbit_anchor"].transform.translation
        q = rover.transform.rotation
        x, y = position.x - anchor.x, position.y - anchor.y
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2),
        )
        stamp_ns = rover.header.stamp.sec * 10**9 + rover.header.stamp.nanosec
        if self.motion_mode == "ellipse":
            if elapsed < self.settle_s:
                return
            t = elapsed - self.settle_s
            ref = ellipse_reference(t, self.radius)
            phase, ref_x, ref_y, ref_yaw = ref[:4]
            distance, ref_radius = math.hypot(x, y), math.hypot(ref_x, ref_y)
            yaw_error = wrap(yaw - ref_yaw)
            at_goal = math.hypot(x - ref_x, y - ref_y) < 0.02 and abs(yaw_error) < math.radians(2)
            if t >= ELLIPSE_DURATION_S and at_goal:
                if self.hold_since is None:
                    self.hold_since = t
            else:
                self.hold_since = None
            if self.hold_since is not None and t - self.hold_since >= ELLIPSE_SETTLE_S:
                self.completed = True
                self.get_logger().info("Ellipse complete: final pose held for three seconds.")
            velocity = (0.0, 0.0, 0.0) if self.completed else ellipse_velocity(x, y, yaw, ref, self.speed)
            self.publish_sample(velocity, (
                elapsed, position.x, position.y, math.degrees(yaw), distance,
                distance - ref_radius, math.degrees(phase), *velocity,
                math.degrees(ref_yaw), math.degrees(yaw_error), stamp_ns, "", "", "",
                ref_x + anchor.x, ref_y + anchor.y,
            ))
            return
        if self.radial_targets:
            if elapsed >= self.settle_s:
                visit = self.radial_index + 1
                velocity, target, held = self.radial_step(x, y, wrap(yaw), stamp)
                distance = math.hypot(x, y)
                self.publish_sample(velocity, (
                    elapsed, position.x, position.y, math.degrees(yaw), distance,
                    distance - target, 0.0, *velocity, 0.0, math.degrees(wrap(yaw)),
                    stamp_ns, target, held, visit, "", "",
                ))
            return
        bearing = math.atan2(y, x)
        reference = heading_reference(bearing, self.heading_mode)
        yaw_error = wrap(yaw - reference)
        if self.motion_start is None:
            # Align while stationary, before starting the orbit or counting laps.
            if self.heading_mode == "tangent" and (elapsed < self.settle_s
                                                  or abs(yaw_error) > math.radians(0.25)):
                command = Twist()
                command.angular.z = max(-0.5, min(0.5, -2.5 * yaw_error))
                self.command.publish(command)
                return
            if elapsed < self.settle_s:
                return
            self.motion_start = self.settle_s if self.heading_mode == "fixed" else elapsed
        if self.previous_bearing is None:
            self.get_logger().info(
                f"Starting {self.heading_mode}-heading orbit: "
                f"{self.radius:.2f} m, {self.speed:.2f} m/s."
            )
        else:
            self.progress += wrap(bearing - self.previous_bearing)
        self.previous_bearing = bearing

        distance = math.hypot(x, y)
        radial_error = distance - self.radius
        self.max_radial_error = max(self.max_radial_error, abs(radial_error))
        self.max_heading_error = max(self.max_heading_error, abs(math.degrees(yaw_error)))
        remaining = self.laps * math.tau - self.progress
        velocity = (0.0, 0.0, 0.0)
        if remaining > 0:
            # Ease in and slow down for the final few degrees of the last lap.
            speed = self.speed * min(
                1.0, max(0.1, elapsed - self.motion_start), max(0.15, remaining / 0.12),
            )
            velocity = orbit_velocity(x, y, yaw, self.radius, speed, self.heading_mode)
        else:
            self.completed = True
            self.get_logger().info(
                f"Completed {self.laps} lap(s). Max radius error {self.max_radial_error:.3f} m; "
                f"max heading error {self.max_heading_error:.2f} deg."
            )
        self.publish_sample(velocity, (
            elapsed, position.x, position.y, math.degrees(yaw), distance,
            radial_error, math.degrees(self.progress), *velocity,
            math.degrees(reference), math.degrees(yaw_error), stamp_ns, "", "", "", "", "",
        ))

    def publish_sample(self, velocity, row):
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = velocity
        self.command.publish(command)
        if self.writer:
            self.writer.writerow((*row, int(self.completed)))
            if self.completed:
                self.file.flush()

    def destroy_node(self):
        if self.file:
            self.file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = None
    try:
        node = RoverOrbit()
        while not stopped and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.25)
    finally:
        if node is not None:
            if rclpy.ok():
                node.command.publish(Twist())
            node.destroy_node()
        rclpy.try_shutdown()
