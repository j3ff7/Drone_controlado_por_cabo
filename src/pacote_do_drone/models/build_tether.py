import argparse
import json
import math
from pathlib import Path

# ============================================================
# CAMINHOS E PASTAS
# ============================================================

raiz_pacote = Path(__file__).resolve().parent
pasta_models = raiz_pacote / 'models_sim'

parser = argparse.ArgumentParser()
parser.add_argument(
    "--parameters",
    type=Path,
    default=raiz_pacote.parent / 'tether_package' / 'parameters' / 'tether_parameters.json',
)
parser.add_argument(
    "--output-dir",
    type=Path,
    default=pasta_models / 'tether',
)
args = parser.parse_args()

caminho_json = args.parameters
pasta_cabo = args.output_dir
pasta_cabo.mkdir(parents=True, exist_ok=True)

caminho_sdf = pasta_cabo / 'model.sdf'
caminho_config = pasta_cabo / 'model.config'

# ============================================================
# FUNÇÕES AUXILIARES (geometria)
# ============================================================

def clamp_min(valor, minimo):
    return max(float(valor), minimo)


def finite_parameter(name, value, *, positive=False, nonnegative=False):
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"Parâmetro {name} precisa ser numérico.") from error
    if not math.isfinite(number):
        raise ValueError(f"Parâmetro {name} precisa ser finito.")
    if positive and number <= 0.0:
        raise ValueError(f"Parâmetro {name} precisa ser positivo.")
    if nonnegative and number < 0.0:
        raise ValueError(f"Parâmetro {name} não pode ser negativo.")
    return number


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


def yaw_pitch_do_segmento(p0, p1):
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dz = p1[2] - p0[2]

    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))

    return yaw, pitch


def gerar_pontos_fixando_ponta(A, B, n, l, sag_para_cima=True, tol=1e-10):
    A = tuple(map(float, A))
    B = tuple(map(float, B))
    d = dist3(A, B)

    if d > n * l + 1e-9:
        raise ValueError(
            f"Ponto de fixação a {d:.3f} m da âncora, mas o cabo só tem {n * l:.3f} m."
        )

    if n * l - d < 1e-6:
        return [
            tuple(A[k] + (B[k] - A[k]) * i / n for k in range(3))
            for i in range(n + 1)
        ]

    sinal = 4.0 if sag_para_cima else -4.0

    def curva(t, s):
        # Interpolation with horizontal tangent at both cable endpoints,
        # plus a smooth arch whose height is controlled by s.
        smoothstep = (
            10.0 * t**3 - 15.0 * t**4 + 6.0 * t**5
        )
        smooth_vertical = A[2] + (B[2] - A[2]) * smoothstep
        arch = sinal * s * math.sin(math.pi * t) ** 4
        return (
            A[0] + (B[0] - A[0]) * t,
            A[1] + (B[1] - A[1]) * t,
            smooth_vertical + arch,
        )

    def marchar(s):
        pts, t = [A], 0.0
        for _ in range(n):
            lo, hi = t, t + 3.0
            for _ in range(80):
                mid = 0.5 * (lo + hi)
                if dist3(curva(mid, s), pts[-1]) < l:
                    lo = mid
                else:
                    hi = mid
            t = 0.5 * (lo + hi)
            pts.append(curva(t, s))
        return pts, t

    s_lo, s_hi = 0.0, n * l
    for _ in range(200):
        s = 0.5 * (s_lo + s_hi)
        _, t_final = marchar(s)
        if t_final > 1.0:
            s_lo = s
        else:
            s_hi = s
        if s_hi - s_lo < tol:
            break

    pts, _ = marchar(0.5 * (s_lo + s_hi))
    pts[-1] = B
    return pts


# ============================================================
# LER PARÂMETROS
# ============================================================

with open(caminho_json, 'r') as f:
    params = json.load(f)

num_links_value = finite_parameter("num_links", params.get("num_links", 50), positive=True)
if not num_links_value.is_integer() or num_links_value < 3:
    raise ValueError("Parâmetro num_links precisa ser inteiro e pelo menos 3.")
num_links = int(num_links_value)

length = finite_parameter("length", params.get("length", 0.05), positive=True)
radius = finite_parameter("radius", params.get("radius", 0.003), positive=True)
densidade_linear = finite_parameter(
    "densidade_linear", params.get("densidade_linear", 0.04), positive=True
)

# Ponto de ancoragem (origem do cabo dentro do proprio model)
ancora_x = finite_parameter("ancora_x", params.get("ancora_x", 0.2))
ancora_y = finite_parameter("ancora_y", params.get("ancora_y", 0.0))
ancora_z = finite_parameter("ancora_z", params.get("ancora_z", 0.0))

# Ponto alvo da ponta do cabo, relativo a ancora (define so a DIREÇÃO;
# quem manda ate onde a ponta chega e num_links * length)
cabo_fim_x = finite_parameter("cabo_fim_x", params.get("cabo_fim_x", 1.0))
cabo_fim_y = finite_parameter("cabo_fim_y", params.get("cabo_fim_y", 0.0))
cabo_fim_z = finite_parameter("cabo_fim_z", params.get("cabo_fim_z", 0.2))

fixar_ponta = bool(params.get("fixar_ponta", False))
# fixacao_* são coordenadas locais do modelo do cabo. No conjunto tethered_system,
# o modelo do cabo recebe um offset vertical de 0.20 m; a referência global deve
# considerar esse offset (ex.: z local 0.1515 m -> z global 0.3515 m).
fixacao_x = finite_parameter("fixacao_x", params.get("fixacao_x", 2.5))
fixacao_y = finite_parameter("fixacao_y", params.get("fixacao_y", 0.0))
fixacao_z = finite_parameter("fixacao_z", params.get("fixacao_z", -0.03))
sag_para_cima = bool(params.get("sag_para_cima", True))
fixar_ponta_kinematica = bool(params.get("fixar_ponta_kinematica", False))

damping_junta = finite_parameter(
    "damping_junta", params.get("damping_junta", 0.5), nonnegative=True
)
friction_junta = finite_parameter(
    "friction_junta", params.get("friction_junta", 0.1), nonnegative=True
)
limite_junta_deg = finite_parameter(
    "limite_junta_deg", params.get("limite_junta_deg", 30.0), positive=True
)

# ============================================================
# GERAÇÃO DOS PONTOS
#   fixar_ponta = false -> cabo reto/esticado
#   fixar_ponta = true  -> cabo com folga, terminando em (fixacao_x/y/z)
# ============================================================

comprimento_total = num_links * length

P0 = (ancora_x, ancora_y, ancora_z)
P3_original = (cabo_fim_x, cabo_fim_y, cabo_fim_z)

direcao = norm3((
    P3_original[0] - P0[0],
    P3_original[1] - P0[1],
    P3_original[2] - P0[2]
))

if fixar_ponta:
    P_fix = (fixacao_x, fixacao_y, fixacao_z)
    pontos_cabo = gerar_pontos_fixando_ponta(
        P0, P_fix, num_links, length, sag_para_cima=sag_para_cima
    )
    print(f"Distância âncora -> ponto fixo: {dist3(P0, P_fix):.4f} m")
    print(f"Folga: {comprimento_total - dist3(P0, P_fix):.4f} m")
else:
    pontos_cabo = [
        (
            P0[0] + direcao[0] * i * length,
            P0[1] + direcao[1] * i * length,
            P0[2] + direcao[2] * i * length,
        )
        for i in range(num_links + 1)
    ]

p_final = pontos_cabo[-1]

comprimentos_reais = [dist3(pontos_cabo[i - 1], pontos_cabo[i]) for i in range(1, len(pontos_cabo))]

print("============================================================")
if fixar_ponta:
    print("GERAÇÃO DO CABO (ponta fixa, com sag)")
else:
    print("GERAÇÃO DO CABO (reto/esticado, sem sag)")
print("============================================================")
print(f"Número de elos: {num_links}")
print(f"Comprimento de cada elo: {length:.6f} m")
print(f"Comprimento total: {comprimento_total:.6f} m")
if fixar_ponta:
    print(f"Altura máx./mín. do cabo (z): {max(p[2] for p in pontos_cabo):.4f} / {min(p[2] for p in pontos_cabo):.4f} m")
else:
    print(f"Direção: ({direcao[0]:.4f}, {direcao[1]:.4f}, {direcao[2]:.4f})")
print(f"Menor elo real: {min(comprimentos_reais):.6f} m")
print(f"Maior elo real: {max(comprimentos_reais):.6f} m")
print(f"Ponto final: ({p_final[0]:.4f}, {p_final[1]:.4f}, {p_final[2]:.4f})")
print("============================================================")

# ============================================================
# INÉRCIAS
# ============================================================

limite_inercia_minima = 1e-5
massa_raiz = 0.02
raio_raiz_visual = 0.005
ixx_raiz = max((2.0 / 5.0) * massa_raiz * raio_raiz_visual ** 2, limite_inercia_minima)

massa_ponta = 0.005
raio_ponta = max(2.5 * radius, 0.006)
raio_colisao_ponta = 0.50 * radius
offset_visual_ponta_z = raio_ponta - raio_colisao_ponta
ixx_ponta = max((2.0 / 5.0) * massa_ponta * raio_ponta ** 2, limite_inercia_minima)

# ============================================================
# GERAÇÃO DO model.sdf (cadeia de links + joints universal)
# ============================================================

limite_rad = math.radians(limite_junta_deg)
limite_xml = f"""
        <limit>
          <lower>{-limite_rad:.6f}</lower>
          <upper>{limite_rad:.6f}</upper>
        </limit>"""
limite_ponta_rad = math.radians(
    finite_parameter(
        "limite_junta_ponta_deg",
        params.get("limite_junta_ponta_deg", limite_junta_deg),
        positive=True,
    )
)
limite_ponta_xml = f"""
        <limit>
          <lower>{-limite_ponta_rad:.6f}</lower>
          <upper>{limite_ponta_rad:.6f}</upper>
        </limit>"""

sdf = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="tether">
    <self_collide>false</self_collide>

    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>

    <link name="raiz_cabo">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <mass>{massa_raiz}</mass>
        <inertia>
          <ixx>{ixx_raiz}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{ixx_raiz}</iyy><iyz>0</iyz><izz>{ixx_raiz}</izz>
        </inertia>
      </inertial>
      <visual name="visual_raiz">
        <geometry><sphere><radius>{raio_raiz_visual}</radius></sphere></geometry>
        <material>
          <ambient>0.1 0.1 0.1 1</ambient>
          <diffuse>0.1 0.1 0.1 1</diffuse>
        </material>
      </visual>
    </link>
"""

parent_link = "raiz_cabo"
for i in range(1, num_links + 1):
    nome_elo = f"segment_{i}"
    p_atual = pontos_cabo[i - 1]
    p_prox = pontos_cabo[i]
    seg_len = dist3(p_atual, p_prox)

    yaw, pitch = yaw_pitch_do_segmento(p_atual, p_prox)
    pose_x = p_atual[0] - ancora_x
    pose_y = p_atual[1] - ancora_y
    pose_z = p_atual[2] - ancora_z

    mass_seg = max(densidade_linear * seg_len, 0.001)
    ixx_seg = max(0.5 * mass_seg * radius ** 2, limite_inercia_minima)
    iyy_zz_seg = max((1.0 / 12.0) * mass_seg * (3 * radius ** 2 + seg_len ** 2), limite_inercia_minima)

    collision_radius_seg = 0.50 * radius
    collision_length_seg = max(0.001, 0.60 * seg_len)

    dynamics_xml = f"""
          <dynamics>
            <damping>{damping_junta}</damping>
            <friction>{friction_junta}</friction>
          </dynamics>"""

    sensor_xml = ""
    if i == 1:
        sensor_xml = """
      <sensor name="sensor_tensao_ancora" type="force_torque">
        <always_on>true</always_on>
        <update_rate>50</update_rate>
        <topic>/cabo/tensao_ancora</topic>
      </sensor>"""

    # A primeira junta da cadeia é esférica (3 graus de liberdade).
    # As demais continuam universais, preservando os limites e a dinâmica
    # definidos pelos parâmetros.
    if i == 1:
        junta_xml = f"""
      <joint name="joint_{i}" type="ball">
        <parent>{parent_link}</parent>
        <child>{nome_elo}</child>
        <pose>0 0 0 0 0 0</pose>
        {sensor_xml}
      </joint>
"""
    else:
        junta_xml = f"""
      <joint name="joint_{i}" type="universal">
        <parent>{parent_link}</parent>
        <child>{nome_elo}</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 1 0</xyz>{limite_xml}
          {dynamics_xml}
        </axis>
        <axis2>
          <xyz>0 0 1</xyz>{limite_xml}
          {dynamics_xml}
        </axis2>
        {sensor_xml}
      </joint>
"""

    sdf += f"""
      <link name="{nome_elo}">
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
    sdf += junta_xml
    parent_link = nome_elo

# ---- elo extra: só a esfera na ponta ----
ponta_x = p_final[0] - ancora_x
ponta_y = p_final[1] - ancora_y
ponta_z = p_final[2] - ancora_z
kinematic_ponta_xml = (
    "\n        <kinematic>true</kinematic>"
    if fixar_ponta_kinematica else ""
)

sdf += f"""
      <link name="ponta_cabo">
        <pose>{ponta_x:.6f} {ponta_y:.6f} {ponta_z:.6f} 0 0 0</pose>
        {kinematic_ponta_xml}
        <enable_wind>false</enable_wind>
        <self_collide>false</self_collide>

        <visual name="visual_ponta_vermelha">
          <pose>0 0 {offset_visual_ponta_z:.6f} 0 0 0</pose>
          <geometry><sphere><radius>{raio_ponta}</radius></sphere></geometry>
          <material>
            <ambient>0.8 0.1 0.1 1</ambient>
            <diffuse>0.8 0.1 0.1 1</diffuse>
          </material>
        </visual>
        <collision name="collision_ponta">
          <geometry><sphere><radius>{raio_colisao_ponta}</radius></sphere></geometry>
        </collision>

        <inertial>
          <mass>{massa_ponta}</mass>
          <inertia>
            <ixx>{ixx_ponta}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{ixx_ponta}</iyy><iyz>0</iyz><izz>{ixx_ponta}</izz>
          </inertia>
        </inertial>
      </link>

      <joint name="joint_ponta" type="universal">
        <parent>{parent_link}</parent>
        <child>ponta_cabo</child>
        <pose>0 0 0 0 0 0</pose>
        <axis>
          <xyz>0 1 0</xyz>{limite_ponta_xml}
          {dynamics_xml}
        </axis>
        <axis2>
          <xyz>0 0 1</xyz>{limite_ponta_xml}
          {dynamics_xml}
        </axis2>
        <sensor name="sensor_tensao_ponta" type="force_torque">
          <always_on>true</always_on>
          <update_rate>50</update_rate>
          <topic>/cabo/tensao_ponta</topic>
        </sensor>
      </joint>
  """

sdf += """
  </model>
</sdf>
"""

with open(caminho_sdf, "w") as f:
    f.write(sdf)
print(f"✓ model.sdf gerado em: {caminho_sdf}")

# ============================================================
# GERAÇÃO DO model.config (metadado exigido pelo esquema model://)
# ============================================================

config = """<?xml version="1.0"?>
<model>
  <name>Tether</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <description>Cabo reto/esticado (cadeia de links rigidos com joints universal), gerado dinamicamente por build_tether.py</description>
</model>
"""

with open(caminho_config, "w") as f:
    f.write(config)
print(f"✓ model.config gerado em: {caminho_config}")

print()
print(f"Para incluir em qualquer world.sdf, use: <uri>model://tether</uri>")
print(f"Garanta que '{pasta_models}' esteja no GZ_SIM_RESOURCE_PATH.")
