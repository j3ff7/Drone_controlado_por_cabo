"""Assemble a rover orbit with a cable rooted at the fixed anchor."""

import json
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from drone_sim.tether_sdf_frames import neutral_segment_frames

ANCHOR_HEIGHT_M = 0.50
ROVER_DECK_HEIGHT_M = 0.20
LINK_LENGTH_M = 0.08
TETHER_CASES = {"symmetric": (0.30, 30), "asymmetric": (1.00, 32)}


def joint(model, name, kind, parent, child):
    connection = ET.SubElement(model, "joint", name=name, type=kind)
    ET.SubElement(connection, "parent").text = parent
    ET.SubElement(connection, "child").text = child
    return connection


def add_mast_visual(chassis, mast_length):
    # The existing rover deck is at z=0.20. Keep the mast non-colliding.
    visual = ET.SubElement(chassis, "visual", name="orbit_mast")
    deck_from_base = ROVER_DECK_HEIGHT_M - float(chassis.findtext("pose").split()[2])
    ET.SubElement(visual, "pose").text = f"0 0 {deck_from_base + mast_length / 2:.8g} 0 0 0"
    cylinder = ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder")
    ET.SubElement(cylinder, "radius").text = "0.018"
    ET.SubElement(cylinder, "length").text = f"{mast_length:.8g}"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0.8 0.22 0.05 1"
    ET.SubElement(material, "diffuse").text = "0.95 0.3 0.05 1"


def build_world(package, directory, radius, tether_case="symmetric", *,
                floor_contacts=False, camera="overview", link_count=None,
                uncapped=False, neutral_frames=False):
    """Prepare a standalone SDF without changing the original rover or tether."""
    if not 2.20 <= radius <= 2.35:
        raise ValueError("The tethered orbit radius must be between 2.20 and 2.35 m.")

    mast_length, default_count = TETHER_CASES[tether_case]
    link_count = default_count if link_count is None else link_count
    if not 3 <= link_count <= 96:
        raise ValueError("Use 3 to 96 links to stay within the generator's mass and length limits.")
    total_length = default_count * LINK_LENGTH_M
    rover_height = ROVER_DECK_HEIGHT_M + mast_length
    tip_rise = rover_height - ANCHOR_HEIGHT_M
    if math.hypot(radius, tip_rise) >= total_length:
        raise ValueError("Requested orbit leaves no geometric slack.")
    params = json.loads((package / "parameters/tether_parameters_catenary.json").read_text())
    params.update(
        num_links=link_count, length=total_length / link_count,
        anchor_x=0.0, anchor_y=0.0, anchor_z=0.0,
        attachment_x=radius, attachment_y=0.0, attachment_z=tip_rise,
        fix_tip=True, kinematic_tip=False, arch_upward=False,
    )
    cable_parameters = directory / "tether_parameters.json"
    cable_parameters.write_text(json.dumps(params))
    subprocess.run(
        [sys.executable, str(package / "models/build_tether.py"), "--parameters",
         str(cable_parameters), "--output-dir", str(directory / "tether")],
        check=True, capture_output=True, text=True, timeout=30,
    )

    world_file = ET.parse(package / "worlds/rover_orbit.sdf")
    world = world_file.find("world")
    if uncapped:
        world.find("physics/real_time_factor").text = "0"
    world.remove(world.find("include"))
    world.find("gui/plugin[@filename='MinimalScene']/camera_pose").text = (
        "1.8 -2.2 1.55 0 0.40 1.86" if camera == "side" else "-4 -5 5.8 0 0.73 0.90"
    )
    if floor_contacts:
        ET.SubElement(world, "plugin", filename="gz-sim-contact-system",
                      name="gz::sim::systems::Contact")
    rover = ET.parse(package / "models/orbit_rover/model.sdf").find("model")
    rover.set("canonical_link", "base_link")
    ET.SubElement(rover, "pose").text = f"{radius:.17g} 0 0 0 0 0"
    chassis = rover.find("link[@name='base_link']")
    chassis.remove(chassis.find("visual[@name='tether_mount_visual']"))
    add_mast_visual(chassis, mast_length)

    cable = ET.parse(directory / "tether/model.sdf").find("model")
    if neutral_frames:
        axes = neutral_segment_frames(cable)
        (directory / "segment_axes.json").write_text(json.dumps(axes))
    for link in cable.findall("link"):
        position = link.find("pose")
        x, y, z, roll, pitch, yaw = map(float, position.text.split())
        position.text = " ".join(
            f"{value:.17g}" for value in (x - radius, y, z + ANCHOR_HEIGHT_M, roll, pitch, yaw)
        )
        if link.get("name").startswith("segment_"):
            # Widen only the rendered cable so it remains visible from the orbit camera.
            link.find("visual/geometry/cylinder/radius").text = "0.006"
            link.find("visual/material/ambient").text = "0.08 0.15 0.23 1"
            link.find("visual/material/diffuse").text = "0.12 0.24 0.38 1"
            if floor_contacts:
                sensor = ET.SubElement(link, "sensor", name="cable_contact", type="contact")
                ET.SubElement(sensor, "always_on").text = "true"
                ET.SubElement(sensor, "update_rate").text = "50"
                contact = ET.SubElement(sensor, "contact")
                ET.SubElement(contact, "collision").text = "collision"
                ET.SubElement(contact, "topic").text = "/tether/segment_contacts"
        rover.append(link)
    for connection in cable.findall("joint"):
        # A spherical coupling lets the rover keep its heading throughout the orbit.
        if connection.get("name") == "tip_joint":
            connection.set("type", "ball")
            connection.remove(connection.find("axis"))
            connection.remove(connection.find("axis2"))
        sensor = connection.find("sensor")
        if sensor is not None:
            connection.remove(sensor)
        rover.append(connection)

    joint(rover, "anchor_mount_fixed", "fixed", "world", "tether_root")
    joint(rover, "rover_mount_fixed", "fixed", "tether_tip", "base_link")
    world.append(rover)
    ET.register_namespace("gz", "http://gazebosim.org/schema")
    ET.indent(world_file)
    output = directory / "rover_tether_orbit.sdf"
    world_file.write(output, encoding="utf-8", xml_declaration=True)
    return output


def write_sensor_config(package, directory, tether_case):
    """Set sensor origins to the physical mast heads for the selected world."""
    mast_length, _ = TETHER_CASES[tether_case]
    config = json.loads((package / "parameters/rover_tether_angle_sensors.json").read_text())
    heights = {"anchor": ANCHOR_HEIGHT_M, "rover": ROVER_DECK_HEIGHT_M + mast_length}
    for sensor in config["sensors"]:
        sensor["mount_xyz_m"][2] = heights[sensor["name"]]
    path = directory / "tether_angle_sensors.json"
    path.write_text(json.dumps(config))
    return path
