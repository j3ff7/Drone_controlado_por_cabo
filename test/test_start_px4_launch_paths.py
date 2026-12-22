import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET


REPO_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = REPO_ROOT / "src/pacote_do_drone/launch/start_px4.launch.py"


def carregar_launch():
    spec = importlib.util.spec_from_file_location("start_px4_launch", LAUNCH_FILE)
    modulo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(modulo)
    return modulo


def test_detecta_pacote_no_checkout_atual(monkeypatch):
    monkeypatch.delenv("DRONE_CABO_PACKAGE_DIR", raising=False)
    modulo = carregar_launch()

    pacote_dir = modulo.encontrar_pacote_dir()

    assert pacote_dir == REPO_ROOT / "src/pacote_do_drone"
    assert (pacote_dir / "models/build_tether.py").is_file()


def test_detecta_px4_embutido_no_projeto(tmp_path, monkeypatch):
    monkeypatch.delenv("PX4_AUTOPILOT_DIR", raising=False)
    modulo = carregar_launch()
    pacote_dir = tmp_path / "projeto/src/pacote_do_drone"
    px4_dir_esperado = tmp_path / "projeto/px4/PX4-Autopilot"
    pacote_dir.mkdir(parents=True)
    px4_dir_esperado.mkdir(parents=True)

    px4_dir = modulo.encontrar_px4_dir(pacote_dir)

    assert px4_dir == px4_dir_esperado


def test_variaveis_de_ambiente_sobrescrevem_diretorios(tmp_path, monkeypatch):
    pacote_dir = tmp_path / "pacote"
    px4_dir = tmp_path / "PX4-Autopilot"
    monkeypatch.setenv("DRONE_CABO_PACKAGE_DIR", str(pacote_dir))
    monkeypatch.setenv("PX4_AUTOPILOT_DIR", str(px4_dir))
    modulo = carregar_launch()

    assert modulo.encontrar_pacote_dir() == pacote_dir
    assert modulo.encontrar_px4_dir(pacote_dir) == px4_dir


def test_modelo_customizado_usa_airframe_x500_padrao():
    modulo = carregar_launch()

    assert modulo.AUTOSTART_ID == "4001"
    assert modulo.GZ_MODEL == "x500_cabo"


def test_execucao_no_terminal_atual_nao_depende_de_dbus():
    modulo = carregar_launch()

    assert modulo.comando_terminal("current", "echo ok") == [
        "bash",
        "-lc",
        "echo ok",
    ]


def test_rover_referenciado_existe_e_fornece_base_link():
    rover_sdf = (
        REPO_ROOT
        / "src/pacote_do_drone/models/models_sim/rover_mecanum/model.sdf"
    )
    raiz = ET.parse(rover_sdf).getroot()

    assert raiz.find("./model[@name='rover_mecanum']") is not None
    assert raiz.find("./model/link[@name='base_link']") is not None


def test_launch_sincroniza_todas_as_dependencias_do_x500_cabo():
    modulo = carregar_launch()

    assert set(modulo.MODELOS_SIM) == {"x500_cabo", "cabo", "rover_mecanum"}


def test_frames_dos_segmentos_do_cabo_nao_acumulam_rotacoes():
    cabo_sdf = (
        REPO_ROOT / "src/pacote_do_drone/models/models_sim/cabo/model.sdf"
    )
    raiz = ET.parse(cabo_sdf).getroot()
    segmentos = raiz.findall("./model/link")
    segmentos = [
        link for link in segmentos if link.attrib["name"].startswith("segment_")
    ]

    assert segmentos
    for segmento in segmentos:
        pose = [float(valor) for valor in segmento.findtext("pose").split()]
        assert pose[3:] == [0.0, 0.0, 0.0]


def test_modelo_carrega_sensor_geometrico_no_lado_do_drone():
    modelo = (
        REPO_ROOT
        / "src/pacote_do_drone/models/models_sim/x500_cabo/model.sdf"
    )
    raiz = ET.parse(modelo).getroot()
    plugin = raiz.find("./model/plugin[@name='drone_cabo::TetherAngleSensor']")

    assert plugin is not None
    assert plugin.findtext("drone_link") == "base_link"
    assert plugin.findtext("segment_prefix") == "segment_"
    assert plugin.findtext("segment_count") == "50"
    assert float(plugin.findtext("tangent_window")) == 0.15


def test_launch_publica_topicos_geometricos_do_sensor():
    modulo = carregar_launch()

    assert "/cabo/drone/t_hat_world" in modulo.VECTOR_TOPICS
    assert "/cabo/drone/t_hat_body" in modulo.VECTOR_TOPICS
    assert "/cabo/drone/azimuth_body" in modulo.SCALAR_TOPICS
    assert "/cabo/drone/elevation_body" in modulo.SCALAR_TOPICS
