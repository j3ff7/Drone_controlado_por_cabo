# Handoff tecnico do projeto drone-cabo

Snapshot produzido em 2026-10-29. Este documento descreve o estado local real,
nao apenas o ultimo commit.

> Atualizacao de 2026-11-11: as worktrees auxiliares
> `/home/lima/codes/ic/drone-cabo-dev` e
> `/home/lima/codes/ic/drone-cabo-shared-port` foram removidas. A unica
> worktree persistente agora e `/home/lima/codes/ic/drone-cabo`. O conteudo
> funcional da antiga worktree `dev` foi preservado nos commits locais
> `15ff963` e `d459630`; o branch `shared` permanece em `bca45a0` e pode ser
> acessado por checkout depois de preservar o estado sujo do `dev-shared`.
> As referencias posteriores a varias worktrees descrevem o snapshot historico
> de 2026-10-29.

## 1. Estado do repositorio

```text
workspace real: /home/lima/codes/ic/drone-cabo
branch:         dev-shared
HEAD:           e20522d87036b83b5efc451bed887aa7a5d9c450
remote:         git@github.com:j3ff7/Drone_controlado_por_cabo.git
origin/dev:     e20522d (igual ao HEAD)
origin/shared:  bca45a0
```

`dev-shared` ainda e apenas um ponteiro local para o mesmo commit de `dev`.
Nao existe commit proprio nesse branch. As historias de `dev-shared` e
`origin/shared` divergiram em 18 commits de cada lado; nao tratar a integracao
como fast-forward ou merge trivial.

A worktree esta muito suja:

- 7 arquivos rastreados modificados;
- 78 entradas nao rastreadas no resumo do Git;
- `results/` ocupa aproximadamente 4.4 GB;
- `px4/` ocupa aproximadamente 3.8 GB;
- `.codegraph/` ocupa aproximadamente 881 MB;
- `build/`, `install/` e `log/` sao gerados e ja ignorados;
- `px4/`, `results/`, `.codegraph/`, `.vscode/` e ambientes locais nao estao
  adequadamente cobertos pelo `.gitignore` deste branch.

Nao executar `git clean`, `git reset --hard` ou `git add .`. Ha trabalho local
funcional e resultados que nao existem em commit algum deste branch.

### Arquivos rastreados modificados

```text
README.md
src/pacote_do_drone/launch/start_px4.launch.py
src/pacote_do_drone/models/build_tether.py
src/pacote_do_drone/models/models_sim/cabo/model.sdf
src/pacote_do_drone/models/models_sim/x500_cabo/model.sdf
src/pacote_do_drone/package.xml
src/pacote_do_drone/pacote_do_drone/sensores.py
```

As mudancas rastreadas dependem destes arquivos ainda nao rastreados:

```text
src/pacote_do_drone/gz_plugins/
src/pacote_do_drone/models/build_tether_angle_sensor.sh
src/pacote_do_drone/models/models_sim/rover_mecanum/
test/test_start_px4_launch_paths.py
tools/
MATLAB/
scenarios/
docs/
```

Um commit apenas dos sete arquivos rastreados ficaria incompleto: o launch
referencia o script do plugin, o modelo referencia `rover_mecanum` e
`libTetherAngleSensor.so`, e os testes/documentacao estao fora do indice.

## 2. Mapa dos branches e decisoes anteriores

### `dev` / `dev-shared`

Arquitetura estrutural oriunda do owner:

```text
X500 base_link
  -> ball drone_cabo_joint
  -> raiz_cabo
  -> 50 segmentos com UniversalJoint
  -> ponta_cabo
  -> fixed ponta_rover_joint
  -> rover_mecanum
```

O modelo inteiro forma uma arvore DART. O rover e declarado como child da
ponta, o que evita segundo parent no terminal. O sensor angular foi portado
localmente para essa arquitetura.

### `shared`

Contem a linha de desenvolvimento mais extensa de PX4/Gazebo, o prototipo
force-based, a documentacao incremental e o experimento MuJoCo versionado. O
commit mais recente e `bca45a0 Add MuJoCo tether reference experiments`.

A decisao registrada em `shared` foi:

- MuJoCo com N=70 como referencia fisica offline;
- Gazebo/PX4 como ambiente operacional;
- evitar cadeia longa de joints DART e closed kinematic loops;
- desenvolver no Gazebo um cabo nodal reduzido, calibrado contra MuJoCo;
- manter a conexao drone-cabo force-based enquanto nao houver constraint
  pontual nativa adequada.

Os fontes MuJoCo nao estao no commit atual de `dev-shared`. Os diretorios
locais `experiments/mujoco_px4/results`, `runtime`, `.venv` e `__pycache__`
permaneceram no disco apos troca de branch, mas os `.py`, XMLs e scripts
rastreados estao em `shared`. Para inspeciona-los sem trocar a worktree, use
`git show origin/shared:<caminho>` ou um worktree separado.

## 3. Dependencias e ambiente

```text
ROS 2:       Humble
Python:      3.10.12
Gazebo Sim:  7.9.0
MATLAB:      R2022a Update 9
PX4:         v1.14.4
PX4 commit:  1555f2bd2229544c43966ab5f94879c41d8e1e01
PX4 remote:  https://github.com/PX4/PX4-Autopilot.git
```

`px4/PX4-Autopilot` e um clone Git independente em detached HEAD. Ele esta
limpo exceto pelas copias nao rastreadas dos modelos:

```text
Tools/simulation/gz/models/cabo/
Tools/simulation/gz/models/rover_mecanum/
Tools/simulation/gz/models/x500_cabo/
```

Essas copias sao regeneradas pelo launch e nao devem ser usadas como fonte.
Nao adicionar a arvore PX4 inteira ao repositorio principal.

## 4. Arquitetura local atual

### Pacote ROS 2

O pacote `src/pacote_do_drone` e `ament_python`. Entrypoints atuais:

```text
sensores     -> pacote_do_drone.sensores:main
mission_test1 -> pacote_do_drone.mission_test1:main
```

`start_px4.launch.py`:

1. descobre o pacote e o checkout PX4 por caminhos relativos ou variaveis
   `DRONE_CABO_PACKAGE_DIR` / `PX4_AUTOPILOT_DIR`;
2. regenera `models/models_sim/cabo/model.sdf` com `build_tether.py`;
3. compila `libTetherAngleSensor.so` em `build/gz_plugins`;
4. copia `x500_cabo`, `cabo` e `rover_mecanum` para o checkout PX4;
5. usa airframe `4001` e `PX4_GZ_MODEL=x500_cabo`;
6. por padrao roda PX4 no terminal atual (`terminal:=current`).

### Parametros fisicos efetivos do tether

Fonte: `src/pacote_do_drone/tether_package/parameters/tether_parameters.json`.

```text
N                         50
comprimento por segmento  0.05 m
comprimento nominal       2.5 m
raio visual               0.003 m
densidade linear          0.04 kg/m
massa por segmento        0.002 kg
massa dos segmentos       0.100 kg
massa raiz / ponta        0.020 / 0.005 kg
massa total aproximada    0.125 kg
joint interno             universal, dois eixos
limites                   +/-30 deg
damping por eixo          0.002
friction                  0
forma inicial             curva, ponta em (2.3, 0, 0.2) m
```

O X500 upstream soma aproximadamente `2.0643 kg`; o rover soma `9 kg`.

`build_tether.py` foi alterado localmente para imprimir poses com `.17g` e
manter os frames dos links sem rotacoes acumuladas. A orientacao foi deslocada
para visual, collision e inertial. Essa mudanca reduziu abortos de construcao
por tolerancia de transform do DART. O SDF gerado e rastreado e deve permanecer
sincronizado com o gerador.

### Sensor angular

`src/pacote_do_drone/gz_plugins/TetherAngleSensor.cc` e observacional. Ele:

- usa as origens de `segment_1...segment_50`;
- estima a tangente local por PCA/interpolacao em janela fisica de `0.15 m`;
- orienta a tangente do cabo para o drone;
- converte world ENU para `base_link` FLU pela atitude do X500;
- publica a 50 Hz em ROS 2 e Gazebo Transport;
- nao usa direcao da forca e nao aplica forca ou torque.

Topicos principais:

```text
/cabo/drone/t_hat_world
/cabo/drone/t_hat_body
/cabo/drone/angles_body
/cabo/drone/angles_world
/cabo/drone/azimuth_body
/cabo/drone/elevation_body
/cabo/drone/azimuth_world
/cabo/drone/elevation_world
/cabo/drone/rpy
/cabo/drone/sensor_status
```

Convencoes:

```text
azimuth   = atan2(t_y, t_x)
elevation = atan2(t_z, hypot(t_x, t_y))
world     = ENU
body      = FLU
```

## 5. Resultados confiaveis

### Sensor cardinal

`results/tether_angle_cardinal_20261009` registrou PASS para N/S/E/W e para
compensacao de atitude. Erro vetorial cardinal reportado: zero dentro da
precisao; compensacao de atitude: aproximadamente `1.21e-6 deg`.

Atencao: em 2026-10-29 uma tentativa de consultar `--help` iniciou a campanha,
pois o script nao usa `argparse`. Os logs N/S/E/W foram tocados, mas a campanha
foi interrompida antes do caso ATTITUDE e nao gerou um novo summary. Nao tratar
essa execucao parcial como nova validacao.

### Catenaria na configuracao drone-rover

Evidencia: `results/tether_catenary_validation/baseline_settled_20261010`.

```text
shape RMS / max            0.0963 / 0.1681 m
erro tangente ancora       29.19 deg
erro tangente drone        11.05 deg
H analitico inferido       0.5835 N
slack geometrico           0.2243 m
```

A catenaria livre analitica cruza o solo (`z_min=-0.153 m`), enquanto o cabo
discreto fica proximo do piso. A comparacao nao valida catenaria livre nessa
pose porque contato/limites de joint mudam a forma.

### Fixture estatico force-based

Evidencia: `results/static_catenary/final_diagnostic_20261010`.

```text
alvos                      (0,0,0) e (0,1.5,2.0) m
shape RMS / max            17.28 / 21.84 mm
erro tangente inferior     6.13 deg
erro tangente superior     1.43 deg
erro endpoint superior     10.39 mm
movimento maximo           2.79 mm
forca do fixture           6 N, saturada
status                     FAIL: sem equilibrio estatico
```

O caso e quase singular: a distancia entre endpoints e `2.5 m`, igual ao
comprimento nominal. A catenaria MATLAB com `H=2 N` requer `2.5032486 m`.

### Fixture com dois terminais mecanicos

Evidencia: `results/static_tether_validation/mechanical_required_20261011_r2`.

```text
anchor_joint_error         0 m
upper_terminal_error       3.283291 m
second_parent_error        true
finite_catenary_geometry   false
collection_authorized      false
status                     FAIL
```

O DART recusa `mast_tip -> ponta_cabo` porque `ponta_cabo` ja e child da
`joint_ponta` universal. Isso atribui segundo parent e fecha um loop
cinematico. Inverter a joint carrega, mas preserva um offset rigido e nao fixa
o centro fisico da ponta no alvo.

### MuJoCo no branch `shared`

O relatorio versionado em `origin/shared:docs/MUJOCO_TEST_REPORT.md` registra:

- X500 puro: RTF 1.0;
- tether N=30 em voo: PASS, RTF 0.429;
- tether N=70 em voo vertical: PASS, RTF 0.0578;
- deslocamento horizontal N=70: PASS, RTF 0.0623;
- sweep de contato N=70: RTF de 0.102 para 0.038 conforme o contato cresce;
- correlacao contatos/RTF: `-0.879`;
- MuJoCo estavel com N=70 a 1000 Hz, mas caro demais para iteracao operacional.

## 6. Validacoes executadas em 2026-10-29

```text
python3 -m pytest -q test/test_start_px4_launch_paths.py  -> 10 passed
build de libTetherAngleSensor.so                         -> PASS
py_compile de tools/launch/pacote                        -> PASS
bash -n dos scripts                                      -> PASS
smoke de descoberta pacote/PX4                           -> PASS
git diff --check                                         -> PASS
simulacao PX4/Gazebo completa                            -> NAO executada
```

Use `python3 -m pytest`; o executavel `pytest` nao estava disponivel
diretamente no `PATH`, apesar de o modulo Python existir.

## 7. Comandos da baseline local

Preparacao:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
bash src/pacote_do_drone/models/build_tether_angle_sensor.sh
colcon build --symlink-install --packages-select pacote_do_drone
source install/setup.bash
```

PX4 + Gazebo:

```bash
ros2 launch pacote_do_drone start_px4.launch.py terminal:=current
```

Monitor:

```bash
ros2 run pacote_do_drone sensores
ros2 topic echo /cabo/drone/t_hat_body
ros2 topic echo /cabo/drone/azimuth_body
ros2 topic echo /cabo/drone/elevation_body
ros2 topic echo /cabo/drone/sensor_status
```

Fixture force-based, esperado FAIL por oscilacao/saturacao:

```bash
./tools/run_static_catenary_validation.sh results/static_catenary/<novo_nome>
```

Preflight mecanico, esperado exit code 2:

```bash
./tools/run_static_tether_validation.sh \
  results/static_tether_validation/<novo_nome>
```

Nao execute `python3 tools/validate_tether_angle_cardinals.py --help`: isso
inicia a campanha. O script atualmente nao oferece CLI de ajuda.

## 8. Riscos e inconsistencias

1. O README e legado e mistura comandos antigos com a integracao local. Os
   documentos em `docs/` sao mais precisos, mas estao nao rastreados.
2. A worktree atual nao e reproduzivel a partir de `dev-shared` sem preservar
   os arquivos nao rastreados.
3. `x500_cabo` depende de modelos copiados para dentro do PX4; essas copias nao
   sao a fonte canonica.
4. O endpoint rover e dinamico, nao uma ancora global estatica.
5. A cadeia de joints do DART nao aceita um segundo terminal estrutural fixo.
6. `L=2.5 m` com endpoints separados exatamente por `2.5 m` nao admite uma
   catenaria pesada com tensao horizontal finita.
7. `results/tether_angles` sozinho ocupa cerca de 4.1 GB.
8. O `.gitignore` deste branch nao protege contra inclusao acidental do PX4,
   resultados, `.codegraph`, `.vscode` ou ambientes virtuais.
9. Os metadados do pacote ainda usam versao `0.0.0`, descricao/licenca TODO e
   maintainer placeholder em `setup.py`.
10. O sensor publica ROS diretamente de um plugin Gazebo e chama
    `rclcpp::init`; validar encerramento e multiplas instancias antes de escalar.

## 9. Recomendacao para o proximo agente

1. Preservar esta worktree antes de qualquer integracao. Criar um commit
   seletivo em branch de checkpoint ou gerar patch/lista de arquivos; nunca
   limpar os nao rastreados primeiro.
2. Corrigir `.gitignore` e selecionar explicitamente codigo/documentacao que
   pertence ao projeto. Nao incluir PX4, resultados brutos, `.codegraph`,
   `.venv`, caches, build ou logs.
3. Nao fazer merge cego entre `dev-shared` e `shared`. Usar worktrees separados
   e portar componentes por commits/arquivos depois de escolher a arquitetura.
4. Recomendacao tecnica atual: manter MuJoCo/N=70 como referencia e seguir a
   estrategia de cabo nodal reduzido no Gazebo descrita em `shared`, em vez de
   tentar fechar a cadeia estrutural DART nas duas extremidades.
5. Para retomar a validacao de catenaria, escolher endpoints com distancia
   estritamente menor que `L` e uma constraint pontual nao estrutural. Declarar
   tolerancias antes do ensaio.
6. Adicionar `argparse`/`--help` ao validador cardinal antes de nova automacao.
7. Somente depois executar uma regressao completa: build ROS, X500 puro,
   startup `x500_cabo`, arm/takeoff/hover/land, sensor e RTF.

## 10. Arquivos de entrada para retomada

```text
docs/AGENT_HANDOFF.md
docs/MARSUPIAL_SYSTEM_IMPLEMENTATION_PLAN.md
docs/TETHER_FORCE_AND_ANGLE_MEASUREMENT.md
docs/TEST_EXECUTION_GUIDE.md
src/pacote_do_drone/launch/start_px4.launch.py
src/pacote_do_drone/models/build_tether.py
src/pacote_do_drone/tether_package/parameters/tether_parameters.json
src/pacote_do_drone/models/models_sim/x500_cabo/model.sdf
src/pacote_do_drone/gz_plugins/TetherAngleSensor.cc
tools/check_static_tether_fixture.py
```

Para consultar a estrategia e os fontes MuJoCo sem alterar esta worktree:

```bash
git show origin/shared:docs/SIMULATION_STRATEGY.md
git show origin/shared:docs/MUJOCO_TEST_REPORT.md
git worktree add ../drone-cabo-shared origin/shared
```
