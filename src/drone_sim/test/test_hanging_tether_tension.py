"""Keep the hanging tether a free-boundary test with passive instrumentation."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

script = Path(__file__).resolve().parents[1] / "scripts/hanging_tether_tension.py"
spec = importlib.util.spec_from_file_location("hanging_tether_tension", script)
hanging = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hanging)


@pytest.mark.parametrize("proof_mass", [0.0, 0.10])
def test_force_instrumentation_does_not_change_the_mechanical_fixture(tmp_path, proof_mass):
    sensor_on, sensor_off = tmp_path / "on", tmp_path / "off"
    sensor_on.mkdir()
    sensor_off.mkdir()
    expected = hanging.build(sensor_on, True, 0, proof_mass)
    assert expected == hanging.build(sensor_off, False, 0, proof_mass)
    assert expected["mass_kg"] == pytest.approx(0.1024)
    assert expected["expected_upper_n"] == pytest.approx(1.00420096 + proof_mass * hanging.G)
    assert expected["expected_inboard_n"] == pytest.approx(0.03138128 + proof_mass * hanging.G)

    world = ET.parse(sensor_on / "world.sdf").find("world")
    tether = world.find("model[@name='tether']")
    assert tether.find("link[@name='tether_tip']") is None
    assert tether.find("joint[@name='mast_attachment']/parent").text == "world"
    assert tether.find("joint[@name='mast_attachment']/child").text == "tether_root"
    assert world.find("model[@name='mast']/link/collision") is None
    sensors = [
        (joint, sensor)
        for joint in tether.findall("joint")
        for sensor in joint.findall("sensor")
    ]
    expected_topics = [
        ("joint_1", hanging.UPPER),
        ("joint_32", hanging.INBOARD),
    ]
    if proof_mass:
        assert expected["expected_lower_n"] == pytest.approx(0.980665)
        assert "expected_free_end_n" not in expected
        body = tether.find("link[@name='proof_mass']")
        assert float(body.findtext("inertial/mass")) == proof_mass
        tip_joint = tether.find("joint[@name='tip_joint']")
        assert tip_joint.get("type") == "ball"
        assert tip_joint.findtext("parent") == "segment_32"
        assert tip_joint.findtext("child") == "proof_mass"
        assert tip_joint.findtext("sensor/force_torque/frame") == "parent"
        expected_topics.append(("tip_joint", hanging.LOWER))
    else:
        assert expected["expected_free_end_n"] == 0
        assert tether.find("link[@name='proof_mass']") is None
        assert tether.find("joint[@name='tip_joint']") is None
    assert [(j.get("name"), s.findtext("topic")) for j, s in sensors] == expected_topics
    for joint, sensor in sensors:
        joint.remove(sensor)
    world.remove(world.find("plugin[@name='gz::sim::systems::ForceTorque']"))
    # Pretty-print whitespace differs after adding/removing the sensor tags.
    assert ET.canonicalize(ET.tostring(world), strip_text=True) == ET.canonicalize(
        ET.tostring(ET.parse(sensor_off / "world.sdf").find("world")),
        strip_text=True,
    )


def test_horizontal_drop_starts_with_slack_and_a_damped_planar_pivot(tmp_path):
    expected = hanging.build(tmp_path, True, 90, 0.1, 0.30)
    world = ET.parse(tmp_path / "world.sdf").find("world")
    control = world.find("gui/plugin[@filename='WorldControl']")
    assert control.findtext("play_pause") == "true"
    assert control.findtext("start_paused") == "true"
    tether = world.find("model[@name='tether']")
    assert expected["initial_slack_m"] == pytest.approx(0.005)
    assert expected["mass_kg"] == pytest.approx(0.1024)
    assert expected["expected_lower_n"] == pytest.approx(0.980665)
    assert [float(v) for v in tether.findtext("link[@name='proof_mass']/pose").split()][:3] == [
        2.555,
        0,
        0,
    ]
    pivot = tether.find("joint[@name='joint_1']")
    assert pivot.get("type") == "revolute"
    assert pivot.findtext("axis/xyz") == "0 1 0"
    assert pivot.find("axis/xyz").get("expressed_in") == "tether_root"
    assert float(pivot.findtext("axis/dynamics/damping")) == 0.30
    assert float(tether.findtext("joint[@name='joint_2']/axis2/dynamics/damping")) == 0.002


def test_upper_angle_uses_the_fixed_mount_and_first_cable_span():
    config = hanging.upper_angle_config()
    assert config["pose_topic"] == hanging.POSES
    (sensor,) = config["sensors"]
    assert sensor["mount"] == {"model": "tether", "link": "tether_root"}
    assert sensor["direction_from"]["link"] == "segment_1"
    assert sensor["direction_to"]["link"] == "segment_2"
    assert hanging.elevation_deg(1, 0, 0) == pytest.approx(0)
    assert hanging.elevation_deg(0, 0, -1) == pytest.approx(90)


def test_wind_applies_to_cable_links_only(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(script.parent))
    from hanging_tether_wind import add_wind

    hanging.build(tmp_path, True, 0, 0.1, 0.30, 0.05)
    world_file = tmp_path / "world.sdf"
    add_wind(world_file)
    world = ET.parse(world_file).find("world")
    assert world.findtext("wind/linear_velocity") == "0 0 0"
    assert world.find("plugin[@name='gz::sim::systems::WindEffects']") is not None
    exposed = {
        link.get("name")
        for link in world.findall("model/link")
        if link.findtext("enable_wind") == "true"
    }
    assert exposed == {f"segment_{i}" for i in range(1, 33)}
    assert (
        world.findtext("model[@name='tether']/link[@name='proof_mass']/enable_wind") == "false"
    )
