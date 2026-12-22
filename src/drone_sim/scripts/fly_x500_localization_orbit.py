"""Fly one constant-height orbit for tether localization assessment."""

import argparse

from fly_x500_tether_hover import HEIGHT_M, HORIZONTAL_M
from fly_x500_tether_lateral import main
from fly_x500_tether_orbit import Orbit


MAX_COMMANDED_ALTITUDE_M = 1.57


def orbit_altitude(value):
    altitude = float(value)
    if not HEIGHT_M <= altitude <= MAX_COMMANDED_ALTITUDE_M:
        raise argparse.ArgumentTypeError(
            f"expected an altitude from {HEIGHT_M:.2f} to {MAX_COMMANDED_ALTITUDE_M:.2f} m"
        )
    return altitude


class LocalizationOrbit(Orbit):
    """Reuse the verified hover geometry while covering all azimuths."""

    radius = HORIZONTAL_M
    laps = (("localization_orbit", HEIGHT_M, 1),)
    align_world_reference = True
    max_flight_height_m = 1.69
    max_tether_span_m = 2.38

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--altitude", type=orbit_altitude, default=HEIGHT_M,
                            help=f"Gazebo world Z in metres (default: {HEIGHT_M:.2f}).")

    @classmethod
    def from_args(cls, node, args):
        flight = cls(node)
        flight.laps = (("localization_orbit", args.altitude, 1),)
        return flight


if __name__ == "__main__":
    raise SystemExit(main(LocalizationOrbit, __doc__))
