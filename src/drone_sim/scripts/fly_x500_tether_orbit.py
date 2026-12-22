"""Fly two fixed-heading circles at different heights in local PX4 SITL."""

import math
import time

from fly_x500_tether_lateral import Flight, main


RADIUS_M = 1.05
HIGH_Z_M = 0.95
LOW_Z_M = 0.73
ORBIT_SPEED_M_S = 0.18
APPROACH_SPEED_M_S = 0.18
MAX_EXTRA_ANGLE_RAD = math.radians(30)


def circle_point(anchor, theta, altitude, radius=RADIUS_M):
    """Return a circular setpoint in Gazebo ENU coordinates."""
    return (anchor[0] + radius * math.cos(theta),
            anchor[1] + radius * math.sin(theta), altitude)


def world_to_ned(target, world_origin, ned_origin):
    """Keep the measured NED/ENU translation at initial hover."""
    dx, dy, dz = (v - origin for v, origin in zip(target, world_origin))
    return ned_origin[0] + dy, ned_origin[1] + dx, ned_origin[2] - dz


class Orbit(Flight):
    """Approach a circle around the actual anchor, then fly it in both directions."""

    hover_wall_timeout_s = 150
    # PX4 heartbeat follows simulator time, which can run well below real time.
    heartbeat_timeout_s = 10
    landing_wall_timeout_s = 55
    radius = RADIUS_M
    laps = (("counterclockwise_high", HIGH_Z_M, 1), ("clockwise_low", LOW_Z_M, -1))
    align_world_reference = False

    def fly(self, center, yaw, world, phases):
        """Retain the same heading through approach, circles and return."""
        anchor = self.anchor
        theta = math.atan2(world[1] - anchor[1], world[0] - anchor[0])
        self.enter_offboard(center, yaw)
        offset = world_to_ned((0, 0, 0), world, center)
        updated_at = self.time_ns

        def point(angle, altitude):
            return circle_point(anchor, angle, altitude, self.radius)

        def send(target):
            nonlocal offset, updated_at
            self.check_limits(anchor, max_xy_distance=2.05)
            if self.align_world_reference:
                local = self.get("LOCAL_POSITION_NED")
                if local:
                    measured_offset = world_to_ned((0, 0, 0), self.world,
                                                   (local.x, local.y, local.z))
                    gain = min(1.0, (self.time_ns - updated_at) * 1e-9 / 0.50)
                    offset = tuple(a + gain * (b - a) for a, b in zip(offset, measured_offset))
                updated_at = self.time_ns
            self.setpoint(world_to_ned(target, (0, 0, 0), offset), yaw)

        def approach(start, end, label):
            started = self.time_ns
            duration = math.dist(start, end) / APPROACH_SPEED_M_S
            deadline = time.monotonic() + duration * 8 + 40
            settled = None
            while time.monotonic() < deadline:
                elapsed = (self.time_ns - started) * 1e-9
                fraction = min(1.0, elapsed / duration) if duration else 1.0
                send(tuple(a + (b - a) * fraction for a, b in zip(start, end)))
                local = self.get("LOCAL_POSITION_NED")
                at_target = (fraction == 1.0 and math.dist(self.world, end) < 0.25
                             and local and math.hypot(local.vx, local.vy, local.vz) < 0.20)
                if not at_target:
                    settled = None
                elif settled is None:
                    settled = self.time_ns
                elif self.time_ns - settled >= 2_000_000_000:
                    return
                self.tick()
            raise RuntimeError(f"{label}: target did not settle.")

        def lap(name, altitude, direction, initial_angle):
            print(f"{name}: circle centered at {anchor[:2]}, z={altitude:.2f} m", flush=True)
            start = self.time_ns
            duration = math.tau * self.radius / ORBIT_SPEED_M_S
            deadline = time.monotonic() + 8 * duration + 15
            phase = {"name": name, "start_ns": start, "end_ns": start,
                     "anchor_world_m": anchor, "altitude_reference_m": altitude,
                     "radius_reference_m": self.radius, "direction": direction,
                     "target_world_m": point(initial_angle, altitude),
                     "theta_start_rad": initial_angle, "speed_reference_m_s": ORBIT_SPEED_M_S,
                     "reference_completed": False, "measured_sweep_deg": 0.0}
            phases.append(phase)
            self.save_progress()
            saved_at = start
            measured_sweep = 0.0
            previous_bearing = math.atan2(self.world[1] - anchor[1], self.world[0] - anchor[0])
            while time.monotonic() < deadline:
                elapsed = (self.time_ns - start) * 1e-9
                progress = math.tau * elapsed / duration
                bearing = math.atan2(self.world[1] - anchor[1], self.world[0] - anchor[0])
                measured_sweep += direction * math.remainder(bearing - previous_bearing, math.tau)
                previous_bearing = bearing
                phase["end_ns"] = self.time_ns
                phase["measured_sweep_deg"] = math.degrees(measured_sweep)
                if self.time_ns - saved_at >= 500_000_000:
                    self.save_progress()
                    saved_at = self.time_ns
                if progress > math.tau + MAX_EXTRA_ANGLE_RAD:
                    raise RuntimeError(f"{name}: measured lap did not close within 30 extra degrees.")
                angle = initial_angle + direction * progress
                send(point(angle, altitude))
                if progress >= math.tau and measured_sweep >= math.tau:
                    phase["reference_completed"] = True
                    self.save_progress()
                    return angle
                self.tick()
            raise RuntimeError(f"{name}: timed out.")

        previous = world
        altitude = world[2]
        for name, altitude, direction in self.laps:
            approach(previous, point(theta, altitude), f"approach to {name}")
            theta = lap(name, altitude, direction, theta)
            previous = point(theta, altitude)
        # Return at the takeoff-hover height if the trial flew above it.
        return_z = min(world[2], altitude) if self.align_world_reference else altitude
        if return_z < altitude:
            approach(previous, point(theta, return_z), "descent before return")
            previous = point(theta, return_z)
        approach(previous, (world[0], world[1], return_z), "return")


if __name__ == "__main__":
    raise SystemExit(main(Orbit, __doc__))
