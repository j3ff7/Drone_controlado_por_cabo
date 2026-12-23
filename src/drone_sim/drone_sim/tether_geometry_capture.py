"""Record cable link origins in world coordinates at synchronized sensor times."""

import csv
from pathlib import Path

from drone_sim.tether_angle_geometry import Pose


def as_pose(transform):
    """Convert a ROS-like transform without depending on ROS message packages."""
    p, q = transform.translation, transform.rotation
    return Pose((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def world_vertices(poses, model):
    """Return segment_1..N and tether_tip; origins are joints, not rod centres."""
    names = {name.rsplit("::", 1)[-1] for name in poses
             if "::" not in name or name.startswith(model + "::")}
    indices = sorted(int(name[8:]) for name in names
                     if name.startswith("segment_") and name[8:].isdigit())
    if not indices or indices != list(range(1, indices[-1] + 1)):
        raise ValueError("Incomplete cable pose batch")
    parent = as_pose(poses[model])
    result = []
    for name in [*(f"segment_{i}" for i in indices), "tether_tip"]:
        transform = poses.get(model + "::" + name)
        if transform is None:
            transform = poses[name]
        result.append(parent.compose(as_pose(transform)))
    return result


class GeometryRecorder:
    """Optional CSV sidecar, sampled at most 10 Hz in simulation time."""

    def __init__(self, path):
        self.path = Path(path) if path is not None else None
        self.handle = None
        self.last_stamp = None

    def __enter__(self):
        if self.path is not None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.handle = self.path.open("x", newline="", buffering=1)
            self.writer = csv.writer(self.handle)
            self.writer.writerow(("sim_s", "sim_time_ns", "vertex", "x_m", "y_m", "z_m",
                                  "qx", "qy", "qz", "qw"))
        return self

    def record(self, stamp, elapsed, poses, model):
        if self.handle is None or (self.last_stamp is not None
                                   and stamp - self.last_stamp < 100_000_000):
            return
        vertices = world_vertices(poses, model)
        self.writer.writerows((elapsed, stamp, i, *p.position, *p.rotation)
                              for i, p in enumerate(vertices))
        self.last_stamp = stamp

    def __exit__(self, *args):
        if self.handle is not None:
            self.handle.close()
