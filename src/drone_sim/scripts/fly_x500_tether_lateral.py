"""Command lateral setpoints for an already airborne X500 in local PX4 SITL."""

import argparse
import json
import math
import os
from pathlib import Path
import time

import rclpy
from pymavlink import mavutil
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

from check_x500_tether_angles import (FRAMES, MODEL, POSE_TOPIC, require_matching_ros_domain,
                                      stamp_ns, vector_xyz)


LEG_OFFSETS_M = (("center_start", 0.0), ("positive_y", 0.55),
                 ("negative_y", -0.55), ("center_return", 0.0))
MAX_SPEED_M_S = 0.16
DWELL_S = 5.0
POSITION_MASK = 0x9F8  # Ignore velocity, acceleration and yaw rate; keep position and yaw.
SITL_ENDPOINT = "udpin:127.0.0.1:14540"
PX4_MODE_OFFBOARD = 6
PX4_MODE_AUTO_LAND = (6 << 8) | 4  # PX4 AUTO main mode, LAND submode.


class Flight:
    """Keep PX4's position controller active while observing Gazebo ground truth."""

    hover_wall_timeout_s = 75
    heartbeat_timeout_s = 2.5
    landing_wall_timeout_s = 20
    max_flight_height_m = 1.35
    max_tether_span_m = 2.25

    @classmethod
    def add_arguments(cls, parser):
        """Register mission-specific arguments, if any."""

    @classmethod
    def from_args(cls, node, args):
        return cls(node)

    def __init__(self, node):
        self.node = node
        self.save_progress = lambda: None
        self.link = mavutil.mavlink_connection(SITL_ENDPOINT, source_system=245)
        self.messages = {}
        self.world = None
        self.time_ns = None
        self.span = None
        self.anchor = None
        self.last_heartbeat = 0.0
        self.last_pose = None
        self.last_mounts = None
        self.subscriptions = [
            node.create_subscription(TFMessage, POSE_TOPIC, self.pose, qos_profile_sensor_data),
            node.create_subscription(TFMessage, "/tf", self.mounts, qos_profile_sensor_data),
        ]

    def pose(self, message):
        """Store the Gazebo world position and exact simulated timestamp."""
        for transform in message.transforms:
            if transform.child_frame_id == MODEL:
                self.world = vector_xyz(transform.transform.translation)
                self.time_ns = stamp_ns(transform.header)
                self.last_pose = time.monotonic()
                break

    def mounts(self, message):
        """Read the separation between the two actual cable attachments."""
        positions = {item.child_frame_id: vector_xyz(item.transform.translation)
                     for item in message.transforms if item.header.frame_id == "world"}
        if all(frame in positions for frame in FRAMES.values()):
            self.anchor = positions[FRAMES["anchor"]]
            self.span = math.dist(positions[FRAMES["drone"]], self.anchor)
            self.last_mounts = time.monotonic()

    def tick(self):
        """Process ROS samples and PX4 messages between setpoints."""
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.004)
            while (packet := self.link.recv_match(blocking=False)) is not None:
                if packet.get_srcSystem() == 1 and packet.get_srcComponent() == 1:
                    self.messages[packet.get_type()] = (time.monotonic(), packet)
        if time.monotonic() - self.last_heartbeat >= 1.0:
            self.link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                         mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.last_heartbeat = time.monotonic()

    def get(self, name):
        """Reject stale autopilot telemetry."""
        received, packet = self.messages.get(name, (0, None))
        timeout = self.heartbeat_timeout_s if name == "HEARTBEAT" else 2.5
        return packet if time.monotonic() - received < timeout else None

    def command(self, command, *params):
        """Send a command to the single local SITL autopilot."""
        self.link.mav.command_long_send(1, 1, command, 0, *params, *([0.0] * (7 - len(params))))

    def wait_for_hover(self):
        """Start only after an operator-commanded takeoff and a settled hover."""
        deadline = time.monotonic() + self.hover_wall_timeout_s
        settled_since = None
        next_report = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            self.tick()
            heartbeat = self.get("HEARTBEAT")
            local = self.get("LOCAL_POSITION_NED")
            attitude = self.get("ATTITUDE")
            ready = (heartbeat and local and attitude and self.world is not None
                     and self.span is not None and self.is_armed(heartbeat)
                     and self.has_fresh_geometry()
                     and heartbeat.system_status == mavutil.mavlink.MAV_STATE_ACTIVE
                     and 0.65 <= self.world[2] <= 1.20 and self.span < 2.18
                     and math.hypot(local.vx, local.vy, local.vz) < 0.18)
            if ready:
                if settled_since is None:
                    settled_since = self.time_ns
                if self.time_ns - settled_since >= 2_000_000_000:
                    return (local.x, local.y, local.z), attitude.yaw
            else:
                settled_since = None
                if time.monotonic() >= next_report:
                    print("Still waiting for a settled hover: "
                          + self.hover_blockers(heartbeat, local, attitude), flush=True)
                    next_report = time.monotonic() + 10.0
        raise RuntimeError("No settled hover. Do not start lateral movement; check takeoff.")

    def hover_blockers(self, heartbeat, local, attitude):
        """Name the unmet start conditions, so a wrong ROS domain or MAVLink port is visible."""
        missing = []
        if heartbeat is None:
            missing.append("no PX4 heartbeat on UDP 14540")
        elif not self.is_armed(heartbeat):
            missing.append("PX4 not armed (take off first)")
        elif heartbeat.system_status != mavutil.mavlink.MAV_STATE_ACTIVE:
            missing.append("PX4 not active")
        if local is None or attitude is None:
            missing.append("no LOCAL_POSITION_NED/ATTITUDE")
        if self.world is None or self.span is None or not self.has_fresh_geometry():
            missing.append("no fresh Gazebo poses over ROS "
                           f"(ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', 'unset')}; "
                           "use the same value as the launch terminal)")
        else:
            if not 0.65 <= self.world[2] <= 1.20:
                missing.append(f"world Z {self.world[2]:.2f} m outside 0.65-1.20 m")
            if self.span >= 2.18:
                missing.append(f"endpoint span {self.span:.2f} m >= 2.18 m")
        if local is not None and math.hypot(local.vx, local.vy, local.vz) >= 0.18:
            missing.append("vehicle still moving")
        return "; ".join(missing) or "settling"

    @staticmethod
    def is_armed(heartbeat):
        """Read the armed flag without changing vehicle state."""
        return bool(heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def setpoint(self, ned, yaw):
        """Send a position-only local NED setpoint with fixed yaw (radians)."""
        self.link.mav.set_position_target_local_ned_send(
            0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, POSITION_MASK,
            *ned, 0, 0, 0, 0, 0, 0, yaw, 0,
        )

    def has_fresh_geometry(self):
        """Require recent Gazebo and sensor frame updates."""
        now = time.monotonic()
        return all(t is not None and now - t < 2.0 for t in (self.last_pose, self.last_mounts))

    def check_limits(self, start_world, max_xy_distance=0.95):
        """Abort rather than continue if feedback, flight mode or slack is lost."""
        heartbeat = self.get("HEARTBEAT")
        if heartbeat is None:
            raise RuntimeError("PX4 heartbeat timed out.")
        if (not self.is_armed(heartbeat)
                or heartbeat.system_status != mavutil.mavlink.MAV_STATE_ACTIVE
                or ((heartbeat.custom_mode >> 16) & 0xFF) != PX4_MODE_OFFBOARD):
            raise RuntimeError("PX4 heartbeat no longer reports armed and active Offboard.")
        if not self.has_fresh_geometry():
            raise RuntimeError("Gazebo pose or sensor frame stream stopped.")
        if (not 0.35 <= self.world[2] <= self.max_flight_height_m
                or self.span >= self.max_tether_span_m
                or math.dist(self.world[:2], start_world[:2]) > max_xy_distance):
            raise RuntimeError(f"Flight envelope exceeded: xyz={self.world}, span={self.span:.2f}")

    def enter_offboard(self, ned, yaw):
        """Prestream position targets before the mode request."""
        start = self.time_ns
        requested = 0.0
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            self.setpoint(ned, yaw)
            self.tick()
            heartbeat = self.get("HEARTBEAT")
            if heartbeat and ((heartbeat.custom_mode >> 16) & 0xFF) == PX4_MODE_OFFBOARD:
                return
            if self.time_ns - start >= 1_500_000_000 and time.monotonic() - requested >= 1:
                self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                             mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_MODE_OFFBOARD)
                requested = time.monotonic()
        raise RuntimeError("PX4 did not accept Offboard.")

    def fly(self, center, yaw, world, phases):
        """Ramp the lateral NED reference, then mark each continuous dwell."""
        self.enter_offboard(center, yaw)
        previous = 0.0
        for label, offset in LEG_OFFSETS_M:
            start = self.time_ns
            settled = None
            world_target = (world[0], world[1] + offset, world[2])
            target = (center[0] + offset, center[1], center[2])
            print(f"{label}: world target {tuple(round(v, 2) for v in world_target)}", flush=True)
            deadline = time.monotonic() + 38
            while time.monotonic() < deadline:
                self.check_limits(world)
                elapsed = (self.time_ns - start) * 1e-9
                traveled = min(abs(offset - previous), MAX_SPEED_M_S * elapsed)
                north = center[0] + previous + math.copysign(traveled, offset - previous)
                self.setpoint((north, target[1], target[2]), yaw)
                local = self.get("LOCAL_POSITION_NED")
                in_position = (traveled >= abs(offset - previous)
                               and math.dist(self.world[:2], world_target[:2]) <= 0.23
                               and abs(self.world[2] - world_target[2]) <= 0.35
                               and local and math.hypot(local.vx, local.vy, local.vz) < 0.22)
                if not in_position:
                    settled = None
                elif settled is None:
                    settled = self.time_ns
                elif self.time_ns - settled >= DWELL_S * 1e9:
                    phases.append({"name": label, "target_ned_m": target,
                                   "target_world_m": world_target,
                                   "start_ns": settled, "end_ns": self.time_ns})
                    previous = offset
                    print(f"{label}: dwell complete", flush=True)
                    break
                self.tick()
            else:
                raise RuntimeError(f"{label}: flight did not settle within the test limits.")

    def land(self):
        """Request landing and wait for the PX4 armed flag to clear."""
        deadline = time.monotonic() + self.landing_wall_timeout_s
        request_at = 0
        while time.monotonic() < deadline:
            heartbeat = self.get("HEARTBEAT")
            if heartbeat is not None and not self.is_armed(heartbeat):
                return True
            in_auto_land = heartbeat and (heartbeat.custom_mode >> 16) == PX4_MODE_AUTO_LAND
            if not in_auto_land and time.monotonic() >= request_at:
                self.command(mavutil.mavlink.MAV_CMD_NAV_LAND)
                request_at = time.monotonic() + 1.0
            self.tick()
        return False


def main(flight_type=Flight, description=__doc__):
    """Fly the fixed-heading experiment and save the realized phase boundaries."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("output", type=Path, help="New JSON file for the flight phases.")
    flight_type.add_arguments(parser)
    args = parser.parse_args()
    if args.output.exists() or not args.output.parent.is_dir():
        parser.error("start the recorder first and give a new phases.json path in its directory")
    require_matching_ros_domain()
    rclpy.init()
    node = rclpy.create_node(f"fly_x500_{flight_type.__name__.lower()}")
    flight = flight_type.from_args(node, args)
    results = {"phases": [], "mission_completed": False, "disarmed_after_landing": False}

    def save_results():
        temporary = args.output.with_suffix(".tmp")
        temporary.write_text(json.dumps(results, indent=2) + "\n")
        temporary.replace(args.output)

    flight.save_progress = save_results
    try:
        print("Waiting for the operator to take off in local PX4 SITL.", flush=True)
        center, yaw = flight.wait_for_hover()
        results["yaw_setpoint_ned_deg"] = math.degrees(yaw)
        flight.fly(center, yaw, flight.world, results["phases"])
        results["mission_completed"] = True
    except (RuntimeError, KeyboardInterrupt) as exc:
        results["failure"] = str(exc) or "interrupted"
        print(results["failure"], flush=True)
    finally:
        heartbeat = flight.get("HEARTBEAT")
        if heartbeat is None:
            heartbeat = flight.messages.get("HEARTBEAT", (None, None))[1]
        if heartbeat is not None and flight.is_armed(heartbeat):
            results["disarmed_after_landing"] = flight.land()
        save_results()
        flight.link.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if results["mission_completed"] and results["disarmed_after_landing"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
