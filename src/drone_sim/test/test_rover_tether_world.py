"""Check the generated chain topology and mast endpoints."""

import json
import shutil
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from drone_sim.rover_tether_world import build_world, write_sensor_config


@pytest.mark.parametrize(("case", "mast", "height", "links"), [
    ("symmetric", 0.30, 0.50, 30),
    ("asymmetric", 1.00, 1.20, 32),
])
def test_world_has_one_joint_tree_and_aligned_sensor_mounts(tmp_path, case, mast, height, links):
    source = Path(__file__).resolve().parents[1]
    package = tmp_path / "share"
    package.mkdir()
    for name in ("models", "worlds"):
        (package / name).symlink_to(source / name, target_is_directory=True)
    shutil.copytree(source / "tether_package/parameters", package / "parameters")
    floor_contacts = case == "asymmetric"
    world = ET.parse(build_world(package, tmp_path, 2.30, case,
                                 floor_contacts=floor_contacts)).find("world")
    model = world.find("model[@name='orbit_rover']")
    joints = model.findall("joint")
    parents = {joint.findtext("child"): joint.findtext("parent") for joint in joints}
    assert len(parents) == len(joints) == len(model.findall("link"))
    for link in parents:
        visited = set()
        while link != "world":
            assert link not in visited
            visited.add(link)
            link = parents[link]

    assert len([link for link in parents if link.startswith("segment_")]) == links
    contact_system = world.find("plugin[@filename='gz-sim-contact-system']")
    assert (contact_system is not None) == floor_contacts
    contact_sensors = model.findall("link/sensor[@type='contact']")
    assert len(contact_sensors) == (links if floor_contacts else 0)
    assert all(sensor.findtext("contact/collision") == "collision" for sensor in contact_sensors)
    mast_visual = model.find("link[@name='base_link']/visual[@name='orbit_mast']")
    assert float(mast_visual.findtext("geometry/cylinder/length")) == pytest.approx(mast)
    config = json.loads(write_sensor_config(package, tmp_path, case).read_text())
    assert {sensor["name"]: sensor["mount_xyz_m"][2] for sensor in config["sensors"]} == {
        "anchor": 0.50, "rover": height,
    }
    for name, x, z in (("tether_root", -2.30, 0.50), ("tether_tip", 0.0, height)):
        xyz = [float(value) for value in model.findtext(f"link[@name='{name}']/pose").split()[:3]]
        assert xyz == pytest.approx([x, 0.0, z])
    assert model.find("joint[@name='joint_1']").get("type") == "ball"
    assert model.find("joint[@name='tip_joint']").get("type") == "ball"


@pytest.mark.parametrize("count", [30, 60, 90])
def test_refined_asymmetric_world_keeps_length_mass_and_collision(tmp_path, count):
    source = Path(__file__).resolve().parents[1]
    package = tmp_path / "share"
    package.mkdir()
    for name in ("models", "worlds"):
        (package / name).symlink_to(source / name, target_is_directory=True)
    (package / "parameters").symlink_to(source / "tether_package/parameters",
                                       target_is_directory=True)
    path = build_world(package, tmp_path, 2.30, "asymmetric", floor_contacts=True,
                       link_count=count, uncapped=True, neutral_frames=True)
    world = ET.parse(path).find("world")
    rods = [node for node in world.findall("model[@name='orbit_rover']/link")
            if node.get("name").startswith("segment_")]
    assert len(rods) == count
    assert sum(float(node.findtext("inertial/mass")) for node in rods) == pytest.approx(0.1024)
    assert all(node.find("collision") is not None for node in rods)
    assert set(json.loads((tmp_path / "segment_axes.json").read_text())) == {
        node.get("name") for node in rods
    }
    assert world.findtext("physics/real_time_factor") == "0"
