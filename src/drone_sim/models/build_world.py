import json
import math
from pathlib import Path

# ============================================================
# FILE PATHS
# ============================================================

package_root = Path(__file__).resolve().parent.parent
parameters_path = package_root /'tether_package' / 'parameters' / 'tether_parameters.json'
models_dir = package_root / 'models'
worlds_dir = package_root / 'worlds'
sdf_path = models_dir / 'tether.sdf'
world_path = worlds_dir / 'my_world.sdf'

models_dir.mkdir(exist_ok=True)
worlds_dir.mkdir(exist_ok=True)

# ============================================================
# HELPERS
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


def lerp(p, q, a):
    return (
        p[0] + (q[0] - p[0]) * a,
        p[1] + (q[1] - p[1]) * a,
        p[2] + (q[2] - p[2]) * a
    )


def bezier_point(p0, p1, p2, p3, t):
    u = 1.0 - t
    tt = t * t
    uu = u * u
    uuu = uu * u
    ttt = tt * t

    px = uuu * p0[0] + 3 * uu * t * p1[0] + 3 * u * tt * p2[0] + ttt * p3[0]
    py = uuu * p0[1] + 3 * uu * t * p1[1] + 3 * u * tt * p2[1] + ttt * p3[1]
    pz = uuu * p0[2] + 3 * uu * t * p1[2] + 3 * u * tt * p2[2] + ttt * p3[2]

    return (px, py, pz)


def segment_yaw_pitch(p0, p1):
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dz = p1[2] - p0[2]

    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))

    return yaw, pitch


def rotate_offset_yaw(x, y, yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)

    return (
        c * x - s * y,
        s * x + c * y
    )


def bezier_points(P0, P1, P2, P3, sample_count):
    curve = []
    for k in range(sample_count + 1):
        t = k / sample_count
        curve.append(bezier_point(P0, P1, P2, P3, t))
    cum = [0.0]
    for k in range(1, len(curve)):
        cum.append(cum[-1] + dist3(curve[k - 1], curve[k]))
    return curve, cum


def bezier_length(P0, P1, P2, P3, sample_count):
    _, cum = bezier_points(P0, P1, P2, P3, sample_count)
    return cum[-1]


def bezier_with_sag(P0, P3, sag):
    dx = P3[0] - P0[0]
    dy = P3[1] - P0[1]
    dz = P3[2] - P0[2]

    P1 = (
        P0[0] + 0.333 * dx,
        P0[1] + 0.333 * dy,
        P0[2] + 0.333 * dz - sag
    )
    P2 = (
        P0[0] + 0.666 * dx,
        P0[1] + 0.666 * dy,
        P0[2] + 0.666 * dz - sag
    )
    return P1, P2


def resample_curve_by_length(curve, cum, num_links, length, P3):
    points = []
    j = 1
    for i in range(num_links + 1):
        if i == num_links:
            points.append(P3)   # Set the exact final point
            continue

        alvo_s = i * length
        while j < len(cum) - 1 and cum[j] < alvo_s:
            j += 1
        s0 = cum[j - 1]
        s1 = cum[j]
        if abs(s1 - s0) < 1e-12:
            a = 0.0
        else:
            a = (alvo_s - s0) / (s1 - s0)
        points.append(lerp(curve[j - 1], curve[j], a))
    return points


# ============================================================
# READ PARAMETERS
# ============================================================

with open(parameters_path, 'r') as f:
    params = json.load(f)

num_links = max(3, int(params.get("num_links", 50)))

length = clamp_min(params.get("length", 0.05), 0.01)
radius = clamp_min(params.get("radius", 0.003), 0.001)

linear_density = float(params.get("linear_density", 0.04))

# Target position of the tether tip
tip_target_x = float(params.get("tip_target_x", 1.0))
tip_target_y = float(params.get("tip_target_y", 0.18))   # May match the anchor y coordinate
tip_target_z = float(params.get("tip_target_z", 0.08))   # Desired tip height

# ============================================================
# TETHER PHYSICS SETTINGS
# ============================================================

total_length = num_links * length

anchor_x = 0.0
anchor_y = 0.18
anchor_z = 0.335

drone_attachment_offset_x = float(params.get("drone_attachment_offset_x", 0.0))
drone_attachment_offset_y = float(params.get("drone_attachment_offset_y", 0.0))
drone_attachment_offset_z = float(params.get("drone_attachment_offset_z", -0.01))

# High damping and friction
joint_damping = float(params.get("joint_damping", 0.5))
joint_friction = float(params.get("joint_friction", 0.1))
joint_limit = float(params.get("joint_limit", 2.0))   # Retained for reference; currently unused
joint_limit_deg = float(params.get("joint_limit_deg", 30.0))  # Universal joint limit in degrees

min_ground_z = max(radius + 0.02, 0.03)

# ============================================================
# GENERATE A SINGLE BEZIER CURVE TO THE TARGET
# ============================================================

P0 = (anchor_x, anchor_y, anchor_z)
P3_original = (tip_target_x, tip_target_y, tip_target_z)

sample_count = max(4000, num_links * 250)

dist_reta_original = dist3(P0, P3_original)

# Horizontal extension direction
dx_xy = tip_target_x - anchor_x
dy_xy = tip_target_y - anchor_y
dist_xy_original = math.hypot(dx_xy, dy_xy)
if dist_xy_original < 1e-9:
    dir_x, dir_y = 1.0, 0.0
else:
    dir_x, dir_y = dx_xy / dist_xy_original, dy_xy / dist_xy_original

# Reference height for maximum sag without ground penetration
z_base = min(anchor_z, tip_target_z)
max_sag = max(0.0, z_base - min_ground_z)

# If the target is out of reach, stretch the tether toward it
if dist_reta_original > total_length:
    direction = norm3((P3_original[0]-P0[0], P3_original[1]-P0[1], P3_original[2]-P0[2]))
    P3 = (P0[0] + direction[0]*total_length,
          P0[1] + direction[1]*total_length,
          P0[2] + direction[2]*total_length)
    final_sag = 0.0
    print("WARNING: Target out of reach. The tether points straight toward it.")
else:
    # Keep the target and adjust sag to match the tether length
    P1_max, P2_max = bezier_with_sag(P0, P3_original, max_sag)
    length_at_max_sag = bezier_length(P0, P1_max, P2_max, P3_original, sample_count)

    if length_at_max_sag >= total_length:
        # The maximum-sag curve is long enough to keep the target
        P3 = P3_original
        lower, upper = 0.0, max_sag
        for _ in range(60):
            midpoint = 0.5*(lower+upper)
            P1_t, P2_t = bezier_with_sag(P0, P3, midpoint)
            comp_t = bezier_length(P0, P1_t, P2_t, P3, sample_count)
            if comp_t < total_length:
                lower = midpoint
            else:
                upper = midpoint
        final_sag = 0.5*(lower+upper)
        print("Kept the target and adjusted sag.")
    else:
        # Extend horizontally if maximum sag is still insufficient
        final_sag = max_sag
        lower = dist_xy_original
        upper = max(dist_xy_original + 0.10, total_length)
        # Find an upper bound beyond the required length
        while True:
            P3_test = (anchor_x + dir_x*upper, anchor_y + dir_y*upper, tip_target_z)
            P1_t, P2_t = bezier_with_sag(P0, P3_test, final_sag)
            comp_t = bezier_length(P0, P1_t, P2_t, P3_test, sample_count)
            if comp_t >= total_length:
                break
            upper *= 1.5
        # Binary-search refinement
        for _ in range(70):
            midpoint = 0.5*(lower+upper)
            P3_test = (anchor_x + dir_x*midpoint, anchor_y + dir_y*midpoint, tip_target_z)
            P1_t, P2_t = bezier_with_sag(P0, P3_test, final_sag)
            comp_t = bezier_length(P0, P1_t, P2_t, P3_test, sample_count)
            if comp_t < total_length:
                lower = midpoint
            else:
                upper = midpoint
        dist_xy_final = 0.5*(lower+upper)
        P3 = (anchor_x + dir_x*dist_xy_final, anchor_y + dir_y*dist_xy_final, tip_target_z)
        print("WARNING: The tether would intersect the ground. Extended the endpoint horizontally.")

P1, P2 = bezier_with_sag(P0, P3, final_sag)
curve, cum = bezier_points(P0, P1, P2, P3, sample_count)
curve_length = cum[-1]

tether_points = resample_curve_by_length(curve, cum, num_links, length, P3)

final_point = tether_points[-1]

# ============================================================
# LINK DIAGNOSTICS
# ============================================================

actual_lengths = [dist3(tether_points[i-1], tether_points[i]) for i in range(1, len(tether_points))]

print("============================================================")
print("GENERATING TETHER (single Bezier curve)")
print("============================================================")
print(f"Number of links: {num_links}")
print(f"Nominal link length: {length:.6f} m")
print(f"Nominal total length: {total_length:.6f} m")
print(f"Bezier curve length: {curve_length:.6f} m")
print(f"Final sag: {final_sag:.4f} m")
print(f"Shortest generated link: {min(actual_lengths):.6f} m")
print(f"Longest generated link: {max(actual_lengths):.6f} m")
print(f"Original endpoint: ({tip_target_x:.4f}, {tip_target_y:.4f}, {tip_target_z:.4f})")
print(f"Actual endpoint:     ({P3[0]:.4f}, {P3[1]:.4f}, {P3[2]:.4f})")
print("============================================================")

# ============================================================
# DRONE SPAWN
# ============================================================

yaw_base = math.atan2(P3[1] - anchor_y, P3[0] - anchor_x)
offset_world_x, offset_world_y = rotate_offset_yaw(
    drone_attachment_offset_x, drone_attachment_offset_y, yaw_base
)

drone_spawn_x = final_point[0] - offset_world_x
drone_spawn_y = final_point[1] - offset_world_y
drone_spawn_z = final_point[2] - drone_attachment_offset_z

print(f"Actual tether tip: ({final_point[0]:.4f}, {final_point[1]:.4f}, {final_point[2]:.4f})")
print(f"Spawn drone:        ({drone_spawn_x:.4f}, {drone_spawn_y:.4f}, {drone_spawn_z:.4f})")
print(f"Suggested yaw:       {yaw_base:.6f} rad")

# ============================================================
# INERTIA
# ============================================================

minimum_inertia = 1e-5
root_mass = 0.02
root_visual_radius = 0.005
root_ixx = max((2.0/5.0)*root_mass*root_visual_radius**2, minimum_inertia)

tip_mass = 0.005   # Added mass for stability
tip_radius = max(2.5*radius, 0.006)
tip_ixx = max((2.0/5.0)*tip_mass*tip_radius**2, minimum_inertia)

# ============================================================
# GENERATE tether.sdf with universal joints and limits
# ============================================================

# Convert the limit from degrees to radians
limit_rad = math.radians(joint_limit_deg)
limit_xml = f"""
        <limit>
          <lower>{-limit_rad:.6f}</lower>
          <upper>{limit_rad:.6f}</upper>
        </limit>"""

sdf = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="flexible_tether">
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
    ixx_seg = max(0.5 * mass_seg * radius**2, minimum_inertia)
    iyy_zz_seg = max((1.0/12.0) * mass_seg * (3*radius**2 + seg_len**2), minimum_inertia)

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
      <sensor name="reel_force_sensor" type="force_torque">
        <always_on>true</always_on>
        <update_rate>50</update_rate>
        <topic>/tether/reel_wrench</topic>
      </sensor>"""

    sdf += f"""
      <link name="{segment_name}">
        <pose>{pose_x:.6f} {pose_y:.6f} {pose_z:.6f} 0 {pitch:.6f} {yaw:.6f}</pose>
        <enable_wind>false</enable_wind>
        <self_collide>false</self_collide>

        <visual name="visual">
          <pose>{seg_len/2:.6f} 0 0 0 1.5708 0</pose>
          <geometry><cylinder><radius>{radius}</radius><length>{seg_len:.6f}</length></cylinder></geometry>
          <material>
            <ambient>0 0 0 1</ambient>
            <diffuse>0 0 0 1</diffuse>
          </material>
        </visual>
        <collision name="collision">
          <pose>{seg_len/2:.6f} 0 0 0 1.5708 0</pose>
          <geometry><cylinder><radius>{collision_radius_seg}</radius><length>{collision_length_seg:.6f}</length></cylinder></geometry>
        </collision>

        <inertial>
          <pose>{seg_len/2:.6f} 0 0 0 0 0</pose>
          <mass>{mass_seg}</mass>
          <inertia>
            <ixx>{ixx_seg}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{iyy_zz_seg}</iyy><iyz>0</iyz><izz>{iyy_zz_seg}</izz>
          </inertia>
        </inertial>
      </link>

      <joint name="joint_{i}" type="universal">
        <parent>{parent_link}</parent>
        <child>{segment_name}</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 1 0</xyz>{limit_xml}
        </axis>
        <axis2>
          <xyz>0 0 1</xyz>{limit_xml}
        </axis2>
        {dynamics_xml}
    {sensor_xml}
      </joint>
  """
    parent_link = segment_name

# ---- Extra link: sphere at the end of the last cylinder ----
tip_x = final_point[0] - anchor_x
tip_y = final_point[1] - anchor_y
tip_z = final_point[2] - anchor_z

sdf += f"""
      <link name="tether_tip">
        <pose>{tip_x:.6f} {tip_y:.6f} {tip_z:.6f} 0 0 0</pose>
        <enable_wind>false</enable_wind>
        <self_collide>false</self_collide>

        <visual name="red_tip_visual">
          <geometry><sphere><radius>{tip_radius}</radius></sphere></geometry>
          <material>
            <ambient>0.8 0.1 0.1 1</ambient>
            <diffuse>0.8 0.1 0.1 1</diffuse>
          </material>
        </visual>
        <collision name="tip_collision">
          <geometry><sphere><radius>{tip_radius}</radius></sphere></geometry>
        </collision>

        <inertial>
          <mass>{tip_mass}</mass>
          <inertia>
            <ixx>{tip_ixx}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{tip_ixx}</iyy><iyz>0</iyz><izz>{tip_ixx}</izz>
          </inertia>
        </inertial>
      </link>

      <joint name="tip_joint" type="universal">
        <parent>{parent_link}</parent>
        <child>tether_tip</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 1 0</xyz>{limit_xml}
        </axis>
        <axis2>
          <xyz>0 0 1</xyz>{limit_xml}
        </axis2>
        {dynamics_xml}
        <sensor name="drone_force_sensor" type="force_torque">
          <always_on>true</always_on>
          <update_rate>50</update_rate>
          <topic>/tether/drone_wrench</topic>
        </sensor>
      </joint>
  """

sdf += """
  </model>
</sdf>
"""




with open(sdf_path, "w") as f:
    f.write(sdf)
print("Generated tether.sdf.")

# ============================================================
# GENERATE my_world.sdf with a ball joint at the anchor
# ============================================================

world = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="tether_world">
    <gravity>0 0 -9.81</gravity>

    <physics name="physics" type="ode">
      <max_step_size>0.0005</max_step_size>
      <real_time_update_rate>2000</real_time_update_rate>
      <real_time_factor>1.0</real_time_factor>
      <ode>
        <solver>
          <type>quick</type>
          <iters>800</iters>
          <sor>1.0</sor>
        </solver>
        <constraints>
          <cfm>1e-6</cfm>
          <erp>0.9</erp>
          <contact_max_correcting_vel>0.5</contact_max_correcting_vel>
          <contact_surface_layer>0.01</contact_surface_layer>
        </constraints>
      </ode>
    </physics>

    <plugin filename="gz-sim-physics-system"           name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"     name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-forcetorque-system"       name="gz::sim::systems::ForceTorque"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <include>
      <uri>model://cable_reel</uri>
      <name>cable_reel</name>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <include>
      <uri>model://tether.sdf</uri>
      <name>dynamic_tether</name>
      <pose>{anchor_x} {anchor_y} {anchor_z} 0 0 0</pose>
      <static>false</static>
    </include>

    <joint name="reel_tether_anchor" type="ball">
      <parent>cable_reel::reel_drum</parent>
      <child>dynamic_tether::tether_root</child>
      <pose>0 0 0 0 0 0</pose>
    </joint>

    <include>
      <uri>model://custom_drone</uri>
      <name>custom_drone</name>
      <pose>{drone_spawn_x:.6f} {drone_spawn_y:.6f} {drone_spawn_z:.6f} 0 0 {yaw_base:.6f}</pose>
    </include>

    <joint name="tether_drone_joint" type="ball">
      <parent>dynamic_tether::tether_tip</parent>
      <child>custom_drone::base_link</child>
    </joint>
  </world>
</sdf>
"""

with open(world_path, "w") as f:
    f.write(world)
print("Generated my_world.sdf.")
