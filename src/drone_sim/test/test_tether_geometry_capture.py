"""Check model-to-world conversion, vertex ordering and synchronized sampling."""

import csv
import math
from types import SimpleNamespace as NS

import pytest

from drone_sim.tether_geometry_capture import GeometryRecorder, world_vertices


def transform(x=0., y=0., z=0., yaw=0.):
    return NS(translation=NS(x=x, y=y, z=z),
              rotation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))


def test_vertices_compose_model_translation_rotation_and_prefer_scoped_links():
    poses = {"vehicle": transform(2., 3., 4., math.pi/2),
             "vehicle::segment_1": transform(1.), "segment_1": transform(999.),
             "vehicle::segment_2": transform(2.), "vehicle::tether_tip": transform(3.),
             "other::segment_90": transform()}
    result = world_vertices(poses, "vehicle")
    for pose, expected in zip(result, [(2., 4., 4.), (2., 5., 4.), (2., 6., 4.)]):
        assert pose.position == pytest.approx(expected)
    assert result[0].rotation == pytest.approx((0, 0, math.sqrt(.5), math.sqrt(.5)))
    poses.pop("vehicle::segment_1")
    poses.pop("segment_1")
    with pytest.raises(ValueError, match="Incomplete"):
        world_vertices(poses, "vehicle")


def test_recorder_preserves_timestamps_throttles_and_does_not_overwrite(tmp_path):
    poses = {"vehicle": transform(), "segment_1": transform(),
             "segment_2": transform(1.), "tether_tip": transform(2.)}
    path = tmp_path / "geometry.csv"
    with GeometryRecorder(path) as recorder:
        for stamp in (2_000_000_000, 2_020_000_000, 2_100_000_000):
            recorder.record(stamp, (stamp-2_000_000_000)*1e-9, poses, "vehicle")
    with path.open() as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 6
    assert [int(row["vertex"]) for row in rows] == [0, 1, 2, 0, 1, 2]
    assert {int(row["sim_time_ns"]) for row in rows} == {2_000_000_000, 2_100_000_000}
    with pytest.raises(FileExistsError):
        with GeometryRecorder(path):
            pass
