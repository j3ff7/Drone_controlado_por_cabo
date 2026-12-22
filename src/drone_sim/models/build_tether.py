import argparse
import json
import math
from pathlib import Path

# ============================================================
# FILE PATHS
# ============================================================

package_root = Path(__file__).resolve().parent
models_dir = package_root / 'models_sim'

parser = argparse.ArgumentParser()
parser.add_argument(
    "--parameters",
    type=Path,
    default=package_root.parent / 'tether_package' / 'parameters' / 'tether_parameters.json',
)
parser.add_argument(
    "--output-dir",
    type=Path,
    default=models_dir / 'tether',
)
args = parser.parse_args()

parameters_path = args.parameters
tether_dir = args.output_dir
tether_dir.mkdir(parents=True, exist_ok=True)

sdf_path = tether_dir / 'model.sdf'
config_path = tether_dir / 'model.config'

# ============================================================
# GEOMETRY HELPERS
# ============================================================

def clamp_min(value, minimum):
    return max(float(value), minimum)


def dist3(p, q):
    return math.sqrt(
        (p[0] - q[0]) ** 2 +
        (p[1] - q[1]) ** 2 +
        (p[2] - q[2]) ** 2
    )


def norm3(v):
    n = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    if n < 1e-12:
        return (1.0, 0.0, 0.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def segment_yaw_pitch(p0, p1):
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dz = p1[2] - p0[2]

    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))

    return yaw, pitch


def points_with_fixed_tip(A, B, n, l, arch_upward=True, tol=1e-10):
    A = tuple(map(float, A))
    B = tuple(map(float, B))
    d = dist3(A, B)

    if d > n * l + 1e-9:
        raise ValueError(
            f"Tip attachment is {d:.3f} m from the anchor, but the tether is only {n * l:.3f} m long."
        )

    if n * l - d < 1e-6:
        return [
            tuple(A[k] + (B[k] - A[k]) * i / n for k in range(3))
            for i in range(n + 1)
        ]

    sinal = 4.0 if arch_upward else -4.0

    def curve(t, s):
        return (
            A[0] + (B[0] - A[0]) * t,
            A[1] + (B[1] - A[1]) * t,
            A[2] + (B[2] - A[2]) * t + sinal * s * t * (1.0 - t),
        )

    def march(s):
        pts, t = [A], 0.0
        for _ in range(n):
            lo, hi = t, t + 3.0
            for _ in range(80):
                mid = 0.5 * (lo + hi)
                if dist3(curve(mid, s), pts[-1]) < l:
                    lo = mid
                else:
                    hi = mid
            t = 0.5 * (lo + hi)
            pts.append(curve(t, s))
        return pts, t

    s_lo, s_hi = 0.0, n * l
    for _ in range(200):
        s = 0.5 * (s_lo + s_hi)
        _, t_final = march(s)
        if t_final > 1.0:
            s_lo = s
        else:
            s_hi = s
        if s_hi - s_lo < tol:
            break

    pts, _ = march(0.5 * (s_lo + s_hi))
    pts[-1] = B
    return pts


# ============================================================
# READ PARAMETERS
# ============================================================

with open(parameters_path, 'r') as f:
    params = json.load(f)

num_links = max(3, int(params.get("num_links", 50)))

length = clamp_min(params.get("length", 0.05), 0.01)
radius = clamp_min(params.get("radius", 0.003), 0.001)

linear_density = float(params.get("linear_density", 0.04))

# Anchor point (tether origin in the model frame)
anchor_x = float(params.get("anchor_x", 0.2))
anchor_y = float(params.get("anchor_y", 0.0))
anchor_z = float(params.get("anchor_z", 0.0))

# Tip target relative to the anchor (sets the direction only;
# num_links * length determines how far the tip reaches)
tip_target_x = float(params.get("tip_target_x", 1.0))
tip_target_y = float(params.get("tip_target_y", 0.0))
tip_target_z = float(params.get("tip_target_z", 0.2))

fix_tip = bool(params.get("fix_tip", False))
attachment_x = float(params.get("attachment_x", 2.5))
attachment_y = float(params.get("attachment_y", 0.0))
attachment_z = float(params.get("attachment_z", -0.03))
arch_upward = bool(params.get("arch_upward", True))
kinematic_tip = bool(params.get("kinematic_tip", False))

joint_damping = float(params.get("joint_damping", 0.5))
joint_friction = float(params.get("joint_friction", 0.1))
joint_limit_deg = float(params.get("joint_limit_deg", 30.0))

# ============================================================
# POINT GENERATION
#   fix_tip = false -> straight, taut tether
#   fix_tip = true  -> slack tether ending at (attachment_x/y/z)
# ============================================================

total_length = num_links * length

P0 = (anchor_x, anchor_y, anchor_z)
P3_original = (tip_target_x, tip_target_y, tip_target_z)

direction = norm3((
    P3_original[0] - P0[0],
    P3_original[1] - P0[1],
    P3_original[2] - P0[2]
))

if fix_tip:
    P_fix = (attachment_x, attachment_y, attachment_z)
    tether_points = points_with_fixed_tip(
        P0, P_fix, num_links, length, arch_upward=arch_upward
    )
    print(f"Anchor-to-attachment distance: {dist3(P0, P_fix):.4f} m")
    print(f"Slack: {total_length - dist3(P0, P_fix):.4f} m")
else:
    tether_points = [
        (
            P0[0] + direction[0] * i * length,
            P0[1] + direction[1] * i * length,
            P0[2] + direction[2] * i * length,
        )
        for i in range(num_links + 1)
    ]

final_point = tether_points[-1]

actual_lengths = [dist3(tether_points[i - 1], tether_points[i]) for i in range(1, len(tether_points))]

print("============================================================")
if fix_tip:
    print("GENERATING TETHER (fixed tip, with sag)")
else:
    print("GENERATING TETHER (straight, no sag)")
print("============================================================")
print(f"Number of links: {num_links}")
print(f"Length per link: {length:.6f} m")
print(f"Total length: {total_length:.6f} m")
if fix_tip:
    print(f"Maximum/minimum tether height (z): {max(p[2] for p in tether_points):.4f} / {min(p[2] for p in tether_points):.4f} m")
else:
    print(f"Direction: ({direction[0]:.4f}, {direction[1]:.4f}, {direction[2]:.4f})")
print(f"Shortest generated link: {min(actual_lengths):.6f} m")
print(f"Longest generated link: {max(actual_lengths):.6f} m")
print(f"Endpoint: ({final_point[0]:.4f}, {final_point[1]:.4f}, {final_point[2]:.4f})")
print("============================================================")

# ============================================================
# INERTIA
# ============================================================

minimum_inertia = 1e-5
root_mass = 0.02
root_visual_radius = 0.005
root_ixx = max((2.0 / 5.0) * root_mass * root_visual_radius ** 2, minimum_inertia)

tip_mass = 0.005
tip_radius = max(2.5 * radius, 0.006)
tip_collision_radius = 0.50 * radius
tip_visual_z_offset = tip_radius - tip_collision_radius
tip_ixx = max((2.0 / 5.0) * tip_mass * tip_radius ** 2, minimum_inertia)

# ============================================================
# GENERATE model.sdf (articulated chain)
# ============================================================

limit_rad = math.radians(joint_limit_deg)
limit_xml = f"""
        <limit>
          <lower>{-limit_rad:.6f}</lower>
          <upper>{limit_rad:.6f}</upper>
        </limit>"""
tip_limit_rad = math.radians(
    float(params.get("tip_joint_limit_deg", joint_limit_deg))
)
tip_limit_xml = f"""
        <limit>
          <lower>{-tip_limit_rad:.6f}</lower>
          <upper>{tip_limit_rad:.6f}</upper>
        </limit>"""
tip_joint_type = str(params.get("tip_joint_type", "universal"))
if tip_joint_type not in ("universal", "ball"):
    raise ValueError("tip_joint_type must be 'universal' or 'ball'.")


def tip_axes_xml(dynamics_xml):
    """A ball joint has no axes or limits; it isolates the terminal stops for A/B tests."""
    if tip_joint_type == "ball":
        return ""
    return f"""
        <axis>
          <xyz>0 1 0</xyz>{tip_limit_xml}
          {dynamics_xml}
        </axis>
        <axis2>
          <xyz>0 0 1</xyz>{tip_limit_xml}
          {dynamics_xml}
        </axis2>"""


sdf = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="tether">
    <self_collide>false</self_collide>

    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>

    <link name="tether_root">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <mass>{root_mass}</mass>
        <inertia>
          <ixx>{root_ixx}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{root_ixx}</iyy><iyz>0</iyz><izz>{root_ixx}</izz>
        </inertia>
      </inertial>
      <visual name="root_visual">
        <geometry><sphere><radius>{root_visual_radius}</radius></sphere></geometry>
        <material>
          <ambient>0.1 0.1 0.1 1</ambient>
          <diffuse>0.1 0.1 0.1 1</diffuse>
        </material>
      </visual>
    </link>
"""

parent_link = "tether_root"
for i in range(1, num_links + 1):
    segment_name = f"segment_{i}"
    current_point = tether_points[i - 1]
    next_point = tether_points[i]
    seg_len = dist3(current_point, next_point)

    yaw, pitch = segment_yaw_pitch(current_point, next_point)
    pose_x = current_point[0] - anchor_x
    pose_y = current_point[1] - anchor_y
    pose_z = current_point[2] - anchor_z

    mass_seg = max(linear_density * seg_len, 0.001)
    ixx_seg = max(0.5 * mass_seg * radius ** 2, minimum_inertia)
    iyy_zz_seg = max((1.0 / 12.0) * mass_seg * (3 * radius ** 2 + seg_len ** 2), minimum_inertia)

    collision_radius_seg = 0.50 * radius
    collision_length_seg = max(0.001, 0.60 * seg_len)

    dynamics_xml = f"""
          <dynamics>
            <damping>{joint_damping}</damping>
            <friction>{joint_friction}</friction>
          </dynamics>"""

    sensor_xml = ""
    if i == 1:
        sensor_xml = """
      <sensor name="root_force_sensor" type="force_torque">
        <always_on>true</always_on>
        <update_rate>50</update_rate>
        <topic>/tether/root_wrench</topic>
      </sensor>"""

    # The first joint is spherical (three degrees of freedom).
    # The remaining joints are universal, with limits and dynamics
    # defined by the parameters.
    if i == 1:
        joint_xml = f"""
      <joint name="joint_{i}" type="ball">
        <parent>{parent_link}</parent>
        <child>{segment_name}</child>
        <pose>0 0 0 0 0 0</pose>
        {sensor_xml}
      </joint>
"""
    else:
        joint_xml = f"""
      <joint name="joint_{i}" type="universal">
        <parent>{parent_link}</parent>
        <child>{segment_name}</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 1 0</xyz>{limit_xml}
          {dynamics_xml}
        </axis>
        <axis2>
          <xyz>0 0 1</xyz>{limit_xml}
          {dynamics_xml}
        </axis2>
        {sensor_xml}
      </joint>
"""

    sdf += f"""
      <link name="{segment_name}">
        <pose>{pose_x:.6f} {pose_y:.6f} {pose_z:.6f} 0 {pitch:.6f} {yaw:.6f}</pose>
        <enable_wind>false</enable_wind>
        <self_collide>false</self_collide>

        <visual name="visual">
          <pose>{seg_len / 2:.6f} 0 0 0 1.5708 0</pose>
          <geometry><cylinder><radius>{radius}</radius><length>{seg_len:.6f}</length></cylinder></geometry>
          <material>
            <ambient>0 0 0 1</ambient>
            <diffuse>0 0 0 1</diffuse>
          </material>
        </visual>
        <collision name="collision">
          <pose>{seg_len / 2:.6f} 0 0 0 1.5708 0</pose>
          <geometry><cylinder><radius>{collision_radius_seg}</radius><length>{collision_length_seg:.6f}</length></cylinder></geometry>
        </collision>

        <inertial>
          <pose>{seg_len / 2:.6f} 0 0 0 0 0</pose>
          <mass>{mass_seg}</mass>
          <inertia>
            <ixx>{ixx_seg}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{iyy_zz_seg}</iyy><iyz>0</iyz><izz>{iyy_zz_seg}</izz>
          </inertia>
        </inertial>
      </link>
    """
    sdf += joint_xml
    parent_link = segment_name

# ---- Extra link: tip sphere only ----
tip_x = final_point[0] - anchor_x
tip_y = final_point[1] - anchor_y
tip_z = final_point[2] - anchor_z
kinematic_tip_xml = (
    "\n        <kinematic>true</kinematic>"
    if kinematic_tip else ""
)

sdf += f"""
      <link name="tether_tip">
        <pose>{tip_x:.6f} {tip_y:.6f} {tip_z:.6f} 0 0 0</pose>
        {kinematic_tip_xml}
        <enable_wind>false</enable_wind>
        <self_collide>false</self_collide>

        <visual name="red_tip_visual">
          <pose>0 0 {tip_visual_z_offset:.6f} 0 0 0</pose>
          <geometry><sphere><radius>{tip_radius}</radius></sphere></geometry>
          <material>
            <ambient>0.8 0.1 0.1 1</ambient>
            <diffuse>0.8 0.1 0.1 1</diffuse>
          </material>
        </visual>
        <collision name="tip_collision">
          <geometry><sphere><radius>{tip_collision_radius}</radius></sphere></geometry>
        </collision>

        <inertial>
          <mass>{tip_mass}</mass>
          <inertia>
            <ixx>{tip_ixx}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{tip_ixx}</iyy><iyz>0</iyz><izz>{tip_ixx}</izz>
          </inertia>
        </inertial>
      </link>

      <joint name="tip_joint" type="{tip_joint_type}">
        <parent>{parent_link}</parent>
        <child>tether_tip</child>
        <pose>0 0 0 0 0 0</pose>{tip_axes_xml(dynamics_xml)}
        <sensor name="tip_force_sensor" type="force_torque">
          <always_on>true</always_on>
          <update_rate>50</update_rate>
          <topic>/tether/tip_wrench</topic>
        </sensor>
      </joint>
  """

sdf += """
  </model>
</sdf>
"""

with open(sdf_path, "w") as f:
    f.write(sdf)
print(f"Generated model.sdf at: {sdf_path}")

# ============================================================
# GENERATE model.config (metadata for model://)
# ============================================================

config = """<?xml version="1.0"?>
<model>
  <name>tether</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <description>Articulated tether generated by build_tether.py</description>
</model>
"""

with open(config_path, "w") as f:
    f.write(config)
print(f"Generated model.config at: {config_path}")

print()
print(f"To include in a world, use: <uri>model://tether</uri>")
print(f"Add '{models_dir}' to GZ_SIM_RESOURCE_PATH.")
