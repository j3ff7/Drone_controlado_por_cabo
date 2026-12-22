"""Check the independent catenary reference and the generated benchmark model."""

import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from static_catenary_benchmark import (  # noqa: E402
    DENSITY, GRAVITY, LENGTH, LOWER, UPPER, catenary, prepare,
)


def test_catenary_reference_endpoints_and_balance():
    point, directions, tensions = catenary(LOWER, UPPER)
    assert point(0) == pytest.approx(LOWER)
    assert point(LENGTH) == pytest.approx(UPPER)
    assert point(LENGTH / 2)[2] < LOWER[2]
    supports = [-sum(t * d[i] for t, d in zip(tensions, directions)) for i in range(3)]
    assert supports == pytest.approx([0, 0, DENSITY * LENGTH * GRAVITY])
    with pytest.raises(ValueError, match="slack"):
        catenary((0, 0, 0), (LENGTH, 0, 0))


@pytest.mark.parametrize("count", [30, 60, 90])
def test_world_keeps_mass_length_and_support_topology(tmp_path, count):
    info = prepare(tmp_path, count)
    assert info["mass_kg"] == pytest.approx(0.096)
    assert info["length_m"] == pytest.approx(2.4)
    world = ET.parse(tmp_path / "world.sdf").find("world")
    cable = world.find("model[@name='tether']")
    assert len(cable.findall("joint")) == count + 2
    assert len({j.findtext("child") for j in cable.findall("joint")}) == count + 2
    for rod in cable.findall("link"):
        if rod.get("name").startswith("segment_"):
            pose = list(map(float, rod.findtext("pose").split()))
            assert pose[3:] == [0, 0, 0]
            assert float(rod.findtext("visual/geometry/cylinder/length")) == pytest.approx(
                LENGTH / count, abs=5e-7
            )
    assert all(math.isfinite(v) for v in info["lower_target_m"])
    assert world.find("./model[@name='ground_plane']/link/collision") is not None
