"""Fly one slack-tether hover waypoint in local PX4 SITL."""

import math
import time

from fly_x500_tether_lateral import Flight, main
from fly_x500_tether_orbit import world_to_ned


# Relative to the measured anchor in XY; Z refers to the vehicle model origin.
HORIZONTAL_M = 1.49
HEIGHT_M = 1.47
HOLD_S = 15.0


class Hover(Flight):
    """Approach a fixed world point while keeping the initial heading."""

    hover_wall_timeout_s = 150
    heartbeat_timeout_s = 10
    landing_wall_timeout_s = 55
    max_flight_height_m = 1.69
    max_tether_span_m = 2.38

    def fly(self, center, yaw, world, phases):
        target = (self.anchor[0] - HORIZONTAL_M, self.anchor[1], HEIGHT_M)
        print(f"Hover world target: {target}", flush=True)
        self.enter_offboard(center, yaw)
        started = self.time_ns
        duration = math.dist(world, target) / 0.10
        settled = None
        deadline = time.monotonic() + 160
        offset = world_to_ned((0.0, 0.0, 0.0), world, center)
        previous_time = started
        while time.monotonic() < deadline:
            self.check_limits(world, max_xy_distance=0.70)
            elapsed = (self.time_ns - started) * 1e-9
            fraction = min(1.0, elapsed / duration) if duration else 1.0
            reference = tuple(a + (b - a) * fraction for a, b in zip(world, target))
            local = self.get("LOCAL_POSITION_NED")
            if local:
                live_offset = world_to_ned((0.0, 0.0, 0.0), self.world,
                                           (local.x, local.y, local.z))
                # Align the controller's position reference only. The localization
                # estimators never receive this position or the PX4 estimate.
                gain = min(1.0, (self.time_ns - previous_time) * 1e-9 / 0.50)
                offset = tuple(a + gain * (b - a) for a, b in zip(offset, live_offset))
            previous_time = self.time_ns
            self.setpoint(world_to_ned(reference, (0, 0, 0), offset), yaw)
            steady = (fraction == 1.0 and math.dist(self.world, target) < 0.14
                      and local and math.hypot(local.vx, local.vy, local.vz) < 0.18)
            if not steady:
                settled = None
            elif settled is None:
                settled = self.time_ns
            elif (self.time_ns - settled) * 1e-9 >= HOLD_S + 4.0:
                phases.append({"name": "localization_hover", "target_world_m": target,
                               "start_ns": settled + 4_000_000_000, "end_ns": self.time_ns})
                return
            self.tick()
        raise RuntimeError("Hover did not settle for the full measurement interval.")


if __name__ == "__main__":
    raise SystemExit(main(Hover, __doc__))
