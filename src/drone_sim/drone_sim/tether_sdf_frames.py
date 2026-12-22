"""Change initial segment frames without moving the rods or their joints."""

import math


def neutral_segment_frames(cable):
    """Eliminate cumulative initial rotations, returning each rod's local axis."""
    rod_axes = {}
    for link in cable.findall("./link"):
        name = link.get("name")
        if not name.startswith("segment_"):
            continue
        index = name.removeprefix("segment_")
        link_pose = link.find("pose")
        x, y, z, _, pitch, yaw = map(float, link_pose.text.split())
        link_pose.text = f"{x:.17g} {y:.17g} {z:.17g} 0 0 0"
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        rod_axes[name] = (cp * cy, cp * sy, -sp)
        for tag in ("visual", "collision", "inertial"):
            pose = link.find(f"{tag}/pose")
            offset, _, _, _, local_pitch, _ = map(float, pose.text.split())
            pose.text = (f"{offset*cp*cy:.17g} {offset*cp*sy:.17g} {-offset*sp:.17g} "
                         f"0 {pitch + local_pitch:.17g} {yaw:.17g}")
        joint = cable.find(f"joint[@name='joint_{index}']")
        for tag, values in (("axis", (-sy, cy, 0)), ("axis2", (sp*cy, sp*sy, cp))):
            axis = joint.find(f"{tag}/xyz")
            if axis is not None:
                axis.text = " ".join(f"{v:.17g}" for v in values)
    return rod_axes
