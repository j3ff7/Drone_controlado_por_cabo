
import copy
import os
from pathlib import Path
from shlex import quote
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration


# ============================================================
# CONFIGURAÇÕES
# ============================================================

def localizar_pacote():
    root = os.environ.get("DRONE_CABO_ROOT")
    candidates = [Path(root).expanduser()] if root else []
    cwd = Path.cwd()
    candidates.extend((cwd, *cwd.parents, *Path(__file__).resolve().parents))
    for candidate in candidates:
        package = candidate / "src" / "pacote_do_drone"
        if (package / "models" / "build_tether.py").is_file():
            return package
    raise FileNotFoundError("Execute na raiz do projeto ou defina DRONE_CABO_ROOT.")


PACKAGE_DIR = localizar_pacote()
PROJECT_ROOT = PACKAGE_DIR.parents[1]
PX4_DIR = Path(os.environ["PX4_AUTOPILOT_DIR"]).expanduser().resolve() if (
    os.environ.get("PX4_AUTOPILOT_DIR")
) else next(
    (path for path in (
        PROJECT_ROOT / "px4" / "PX4-Autopilot",
        PROJECT_ROOT / "PX4-Autopilot",
        Path.home() / "PX4-Autopilot",
    ) if path.is_dir()),
    PROJECT_ROOT / "px4" / "PX4-Autopilot",
)

MODELS_SIM_DIR = os.path.join(
    PACKAGE_DIR,
    "models",
    "models_sim",
)

BUILD_TETHER_SCRIPT = os.path.join(
    PACKAGE_DIR,
    "models",
    "build_tether.py",
)

CATENARY_TETHER_PARAMETERS = os.path.join(
    PACKAGE_DIR,
    "tether_package",
    "parameters",
    "tether_parameters_catenaria.json",
)

PX4_WORLD_SDF = os.path.join(
    PX4_DIR,
    "Tools",
    "simulation",
    "gz",
    "worlds",
    "default.sdf",
)

PX4_MODELS_DIR = os.path.join(
    PX4_DIR,
    "Tools",
    "simulation",
    "gz",
    "models",
)

CONNECTION_WORLD_SDF = os.path.join(
    MODELS_SIM_DIR,
    "sistema_cabeado",
    "world.sdf",
)

PX4_BIN = os.path.join(
    PX4_DIR,
    "build",
    "px4_sitl_default",
    "bin",
    "px4",
)

PX4_ROOTFS = Path(PX4_BIN).parents[1] / "rootfs"


# ============================================================
# NOMES DOS MODELOS E INSTÂNCIAS
# ============================================================

DRONE_BRIDGE_MODEL_NAME = "x500_cabo"
ROS_DISTRO = os.environ.get("ROS_DISTRO", "humble")
ROS_SETUP = Path("/opt/ros") / ROS_DISTRO / "setup.bash"
GARDEN_BRIDGE = (
    Path.home() / ".local/share/drone-cabo/garden-bridge/opt/ros/humble"
)


# ============================================================
# MONTAGEM DO MUNDO
# ============================================================

def montar_mundo_px4(runtime_world):
    """Acrescenta os modelos do sistema cabeado ao mundo default do PX4."""

    mundo_px4 = ET.parse(PX4_WORLD_SDF)

    raiz_px4 = mundo_px4.getroot()
    raiz_px4.set("version", "1.10")

    mundo = raiz_px4.find("world")

    if mundo is None:
        raise ValueError(
            f"SDF do PX4 não contém <world>: {PX4_WORLD_SDF}"
        )

    fisica = mundo.find("physics")

    if fisica is None:
        raise ValueError(
            f"SDF do PX4 não contém <physics>: {PX4_WORLD_SDF}"
        )

    for nome, valor in (
        ("max_step_size", "0.004"),
        ("real_time_update_rate", "250"),
    ):

        elemento = fisica.find(nome)

        if elemento is None:
            elemento = ET.SubElement(fisica, nome)

        elemento.text = valor

    fragmento = ET.parse(CONNECTION_WORLD_SDF).getroot()

    world_fragmento = fragmento.find("world")

    if world_fragmento is None:
        raise ValueError(
            f"SDF de conexão não contém <world>: {CONNECTION_WORLD_SDF}"
        )

    for elemento in world_fragmento:
        mundo.append(copy.deepcopy(elemento))

    ET.indent(mundo_px4, space="  ")

    mundo_px4.write(
        runtime_world,
        encoding="utf-8",
        xml_declaration=True,
    )


# ============================================================
# TRATAMENTO DE ERROS
# ============================================================

def abortar(acoes, mensagem):

    acoes.append(
        LogInfo(
            msg=f"[start_px4] ERRO: {mensagem}"
        )
    )

    acoes.append(
        EmitEvent(
            event=Shutdown(reason=mensagem)
        )
    )

    return acoes


# ============================================================
# SCRIPT DE INICIALIZAÇÃO
# ============================================================

def montar_script_inicializacao(runtime_dir, gui, autostart):
    """Inicia Gazebo, ponte ROS-Gazebo e PX4."""

    bridge_prefix = os.environ.get("DRONE_CABO_GZ_BRIDGE_PREFIX")
    if not bridge_prefix and ROS_DISTRO == "humble":
        bridge_prefix = str(GARDEN_BRIDGE)
    bridge = "ros2 run ros_gz_bridge parameter_bridge"
    pose_bridge_arg = "'/world/default/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'"
    pose_bridge_process = ""
    if bridge_prefix:
        prefix = Path(bridge_prefix).expanduser().resolve()
        executable = prefix / "lib/ros_gz_bridge/parameter_bridge"
        if not executable.is_file():
            raise FileNotFoundError(
                f"Ponte Gazebo ausente: {executable}. "
                "Consulte 'Execução local com Humble e Gazebo Garden' no README."
            )
        bridge = (
            f'LD_LIBRARY_PATH={quote(str(prefix / "lib"))}:${{LD_LIBRARY_PATH:-}} '
            f"{quote(str(executable))}"
        )
        if ROS_DISTRO == "humble":
            pose_bridge_arg = ""
            pose_bridge_process = """
"$(ros2 pkg prefix pacote_do_drone)/lib/pacote_do_drone/ponte_poses_garden" &
PID_POSES=$!
SIM_PIDS+=("$PID_POSES")
"""
    resources = quote(f"{runtime_dir}:{MODELS_SIM_DIR}:{PX4_MODELS_DIR}")

    return f'''#!/usr/bin/env bash

set -eo pipefail

# Registra a saída geral da inicialização
exec > >(tee {quote(str(runtime_dir / "startup.log"))}) 2>&1

echo "=========================================="
echo "[start_px4] Início da inicialização"
echo "[start_px4] Data: $(date)"
echo "[start_px4] GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH"
echo "=========================================="

# --------------------------------------------------
# Ambiente ROS 2
# --------------------------------------------------

source {quote(str(ROS_SETUP))}

# O VS Code instalado via Snap injeta bibliotecas incompatíveis com os
# executáveis nativos do Gazebo e do GNOME Terminal.
unset SNAP SNAP_NAME SNAP_INSTANCE SNAP_COMMON SNAP_DATA SNAP_USER_DATA \\
  SNAP_USER_COMMON SNAP_REVISION SNAP_ARCH SNAP_LIBRARY_PATH

export WORLD=default


# --------------------------------------------------
# Caminhos dos modelos
# --------------------------------------------------

export GZ_SIM_RESOURCE_PATH={resources}${{GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}}


SIM_PIDS=()


# --------------------------------------------------
# Encerramento dos processos
# --------------------------------------------------

encerrar_simulacao() {{

  status=$?

  trap - EXIT INT TERM HUP

  echo "[start_px4] Encerrando Gazebo, ponte ROS-Gazebo e PX4..."

  for pid in "${{SIM_PIDS[@]}}"; do
    kill -INT "$pid" 2>/dev/null || true
  done

  sleep 2

  for pid in "${{SIM_PIDS[@]}}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done

  for pid in "${{SIM_PIDS[@]}}"; do
    wait "$pid" 2>/dev/null || true
  done

  exit "$status"
}}

trap 'status=$?; echo "[start_px4] ERRO na linha $LINENO (status $status)"' ERR

trap encerrar_simulacao EXIT
trap 'exit 0' INT
trap 'exit 143' TERM HUP


# --------------------------------------------------
# Aguarda o mundo Gazebo
# --------------------------------------------------

esperar_mundo() {{

  for i in $(seq 1 120); do

    if gz topic -l | grep -Fx "/world/$WORLD/clock" >/dev/null; then
      return 0
    fi
    if ! kill -0 "$PID_GZ" 2>/dev/null; then
      break
    fi

    sleep 1

  done

  echo "[start_px4] ERRO: o mundo PX4 default não ficou disponível." >&2

  exit 1
}}


# --------------------------------------------------
# Inicialização do Gazebo
# --------------------------------------------------

echo "[start_px4] Iniciando Gazebo com o mundo default do PX4..."

gz sim {"-s " if not gui else ""}-r -v 2 {quote(str(runtime_dir / "default.sdf"))} &

PID_GZ=$!

SIM_PIDS+=("$PID_GZ")


esperar_mundo


# --------------------------------------------------
# Ponte Gazebo -> ROS 2
# --------------------------------------------------

echo "[start_px4] Iniciando ponte de poses e tensoes Gazebo -> ROS 2..."

{bridge} \\
  {pose_bridge_arg} \\
  '/cabo/tensao_ancora@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench' \\
  '/cabo/tensao_ponta@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench' &

PID_BRIDGE=$!

SIM_PIDS+=("$PID_BRIDGE")
{pose_bridge_process}

sleep 2
for pid in "${{SIM_PIDS[@]}}"; do
  kill -0 "$pid" 2>/dev/null || wait "$pid" || exit "$?"
done

echo "[start_px4] Ponte de poses e tensoes iniciada."


# --------------------------------------------------
# Inicialização do PX4 - Drone
# --------------------------------------------------

echo "[start_px4] Iniciando PX4 do drone (airframe {autostart})..."

(
  unset PX4_GZ_MODEL PX4_SIM_MODEL
  export PX4_GZ_STANDALONE=1
  export PX4_GZ_WORLD="$WORLD"
  export PX4_GZ_MODEL_NAME="{DRONE_BRIDGE_MODEL_NAME}"
  export PX4_SYS_AUTOSTART={autostart}
  exec {quote(PX4_BIN)} -d -i 0 -w {quote(str(runtime_dir))} {quote(str(PX4_ROOTFS / "etc"))}
) &

PID_DRONE=$!


# --------------------------------------------------
SIM_PIDS+=("$PID_DRONE")


# --------------------------------------------------
# Aguarda encerramento da simulação
# --------------------------------------------------

set +e

wait -n "${{SIM_PIDS[@]}}"

status=$?

set -e

exit "$status"

'''


# ============================================================
# PREPARAÇÃO E INICIALIZAÇÃO
# ============================================================

def preparar_e_iniciar(context, *args, **kwargs):

    acoes = []

    gerar_cabo = (
        LaunchConfiguration("gerar_cabo")
        .perform(context)
        .lower() == "true"
    )

    so_sincronizar = (
        LaunchConfiguration("so_sincronizar")
        .perform(context)
        .lower() == "true"
    )
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    airframes = PX4_ROOTFS / "etc/init.d-posix/airframes"
    autostart = "4022" if (airframes / "4022_gz_x500_cabo").is_file() else "4001"

    required = [
        ROS_SETUP, PX4_WORLD_SDF,
        CONNECTION_WORLD_SDF,
        Path(MODELS_SIM_DIR) / "x500_cabo/model.sdf",
        Path(MODELS_SIM_DIR) / "poste_catenaria/model.sdf",
    ]
    if not so_sincronizar:
        required.extend((PX4_BIN, airframes / (
            "4022_gz_x500_cabo" if autostart == "4022" else "4001_gz_x500"
        )))
    for path in required:
        if not Path(path).is_file():
            return abortar(acoes, f"arquivo ou executavel nao encontrado: {path}")

    try:
        build_dir = PROJECT_ROOT / "build"
        build_dir.mkdir(exist_ok=True)
        runtime_dir = Path(tempfile.mkdtemp(prefix="px4-poste-", dir=build_dir))
        if gerar_cabo:
            subprocess.run(
                [
                    "python3",
                    BUILD_TETHER_SCRIPT,
                    "--parameters",
                    CATENARY_TETHER_PARAMETERS,
                    "--output-dir",
                    str(runtime_dir / "cabo"),
                ],
                capture_output=True,
                text=True,
                timeout=120,
                check=True,
            )
        else:
            shutil.copytree(Path(MODELS_SIM_DIR) / "cabo", runtime_dir / "cabo")
        montar_mundo_px4(runtime_dir / "default.sdf")
        if so_sincronizar:
            return [LogInfo(msg=f"[start_px4] Cenario preparado em {runtime_dir}")]
        script = montar_script_inicializacao(runtime_dir, gui, autostart)
    except subprocess.CalledProcessError as erro:
        return abortar(acoes, f"build_tether.py falhou: {erro.stderr}")
    except (OSError, ET.ParseError, ValueError, subprocess.TimeoutExpired) as erro:
        return abortar(acoes, str(erro))

    processo = ExecuteProcess(cmd=["bash", "-c", script], output="screen")
    return [
        LogInfo(msg=f"[start_px4] Cenario: {runtime_dir} | ROS 2: {ROS_DISTRO}"),
        RegisterEventHandler(OnProcessExit(
            target_action=processo, on_exit=[EmitEvent(event=Shutdown())],
        )),
        processo,
    ]


# ============================================================
# DESCRIÇÃO DO LAUNCH
# ============================================================

def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "gerar_cabo",
            default_value="true",
            description="Regenera o modelo do cabo antes de iniciar a simulação.",
        ),

        DeclareLaunchArgument(
            "so_sincronizar",
            default_value="false",
            description="Prepara o mundo e o cabo sem iniciar Gazebo ou PX4.",
        ),

        DeclareLaunchArgument("gui", default_value="true"),

        OpaqueFunction(
            function=preparar_e_iniciar
        ),

    ])
