# Sensor de ângulo do cabo e testes com rover

Guia para reproduzir os ensaios no Gazebo Garden com ROS 2 Humble.
Os testes com rover e poste-âncora **não exigem PX4 nem QGroundControl**.
Os vídeos e CSVs da máquina original não são distribuídos pelo Git: os
comandos abaixo geram novos dados.

Para o ensaio equivalente em voo, veja o [teste com o X500](TESTE_ANGULOS_X500.md).

## 1. Preparar a máquina

Use o branch `dev-rogerio` com o commit `51f0318` ou versão posterior
que contenha esse commit. Para um primeiro clone (é preciso ter acesso
ao repositório):

```bash
git clone --branch dev-rogerio https://github.com/j3ff7/Drone_controlado_por_cabo.git
cd Drone_controlado_por_cabo
```

Em um clone existente, entre na raiz do projeto e confira `git branch --show-current`
antes de atualizar. Não substitua alterações locais para seguir este guia.
O procedimento abaixo pressupõe o Ubuntu 22.04 com ROS 2 Humble, `colcon`
e Gazebo Garden disponíveis. A interface e a gravação de vídeo também
precisam de uma sessão gráfica X11, `xwininfo` e `ffmpeg`:

```bash
gz sim --versions                           # deve listar Gazebo Sim 7.x
gz topic --force-version 12 --help          # ferramentas de transporte do Garden
sudo apt install ffmpeg x11-utils           # somente se precisar gravar vídeo
```

O rover usa a ponte **Humble/Garden**. A ponte Humble padrão para Fortress
não serve como substituta. Com o repositório APT da OSRF já configurado,
instale a ponte em uma pasta do usuário, sem substituir a do sistema:

```bash
mkdir -p "$HOME/.local/share/tethered-drone/garden-bridge"
pasta_debs="$(mktemp -d)"
(
  cd "$pasta_debs" &&
  apt download ros-humble-ros-gzgarden-bridge ros-humble-ros-gzgarden-interfaces &&
  for pacote in ./*.deb; do
    dpkg-deb -x "$pacote" "$HOME/.local/share/tethered-drone/garden-bridge" || exit
  done
)
```

O cenário detecta essa pasta automaticamente. Se a ponte já estiver em
outro local, defina `TETHERED_DRONE_GZ_BRIDGE_PREFIX` com o prefixo que
contém `lib/ros_gz_bridge/parameter_bridge`.

Compile na raiz do projeto:

```bash
source /opt/ros/humble/setup.bash
colcon --log-base log/drone-sim build --base-paths src/drone_sim \
  --build-base build/drone-sim --install-base install/drone-sim \
  --symlink-install --packages-select drone_sim
source install/drone-sim/local_setup.bash
```

Em cada novo terminal usado para simular ou ler ROS 2, entre na **mesma
raiz do projeto** e repita os dois comandos `source`. Use o mesmo
`ROS_DOMAIN_ID` e a mesma partição Gazebo (`GZ_PARTITION`), se definidos.

## 2. Integrar o sensor ao veículo ou ao poste

O sensor é o nó ROS 2 `tether_angle_sensor`. Ele mede a **direção local
do cabo** pelas poses do Gazebo. Não aplica força, não mede tração e não
cria a junta física. A unidade de reutilização é uma entrada em
`sensors` no JSON: pode haver uma só entrada ou uma em cada ponta.

1. **Fixe o cabo no SDF.** Use a junta terminal da montagem. Defina a
   referência do sensor no corpo rígido (chassi, suporte do drone ou
   poste), e não em um elo que gira livremente com o cabo.
2. **Escolha dois pontos vizinhos no cabo.** Ordene-os da extremidade
   para dentro do cabo. No início da cadeia pode ser `segment_1` →
   `segment_2`; no final, `tether_tip` → último `segment_N`. Confirme
   onde ficam as origens dos links no SDF. Inverter os pontos inverte
   a direção. Usar a outra ponta do cabo mede a corda inteira, não a
   direção local junto ao suporte.
3. **Configure o JSON.** Use nomes reais do fluxo de poses. `mount`
   aceita um `model` e, opcionalmente, um `link` rígido. Defina
   `mount_xyz_m` (posição em metros), `mount_rpy_deg` (roll, pitch e
   yaw em graus), `direction_from`, `direction_to`, `name` e `frame_id`.
   Use nomes de sensor e frames TF distintos. A translação do sensor
   posiciona os eixos no Gazebo, mas não muda os pontos amostrados.
   A orientação do sensor muda a leitura local.

| Montagem existente | Referência do sensor | Trecho observado |
| --- | --- | --- |
| Rover `orbit_rover` | Origem do modelo + 0,50 m em Z no caso simétrico; +1,20 m no assimétrico | `tether_tip` → último segmento de `orbit_rover` |
| Poste-âncora do rover `orbit_anchor` | Origem do poste + 0,50 m em Z, nos dois casos | `segment_1` → `segment_2`, ambos em `orbit_rover` |
| Drone `x500_tethered` | Link rígido `tether_root`, sem deslocamento adicional | `segment_1` → `segment_2` |
| Poste-âncora do X500 `catenary_post` | Origem do poste + 0,1515 m em Z | `tether_tip` → último segmento de `x500_tethered` |

Exemplos completos: [rover e poste-âncora](../src/drone_sim/tether_package/parameters/rover_tether_angle_sensors.json)
e [X500 e poste-âncora](../src/drone_sim/tether_package/parameters/tether_angle_sensors.json).
Na montagem do rover, o launch ajusta a altura conforme `tether_case`.
No JSON, `last_segment_prefix: "segment_"` seleciona o maior sufixo
numérico disponível no modelo do cabo.

**Checagem rápida, sem movimento.** No terminal 1, abra o rover com o
poste-âncora e o cabo. O launch já inicia o adaptador de poses e os dois
sensores:

```bash
ros2 launch drone_sim rover_orbit.launch.py tether:=true tether_case:=symmetric drive:=false
```

No terminal 2:

```bash
ros2 topic echo --once --qos-reliability best_effort /tether/anchor/angles_sensor_deg
ros2 topic echo --once --qos-reliability best_effort /tether/rover/angles_sensor_deg
ros2 run tf2_ros tf2_echo world orbit_rover_tether_sensor
```

`vector.x` é o azimute (de +X para +Y) e `vector.y` é a elevação
(0° na horizontal, +90° para baixo), ambos em graus no
`header.frame_id`. Com o rover parado em +X e alinhado a +X, espere
azimute próximo de 0° na âncora e de ±180° no rover. Confirme no
Gazebo que a seta amarela aponta para dentro do cabo e os eixos RGB
seguem o suporte. Azimute `NaN` na vertical é esperado; não significa
falha de elevação. Os tópicos `angles_world_deg` e `direction_world`
permitem conferir a leitura no mundo.

**Outro veículo ou poste.** Copie um JSON de exemplo, adapte as
montagens e o tópico `pose_topic` ao nome do mundo. Abaixo está um exemplo
com **um único sensor no poste-âncora do rover**. Em outro cenário,
substitua os nomes dos modelos e links pelos nomes daquele cenário:

```json
{
  "pose_topic": "/world/rover_orbit/pose/info",
  "world_frame": "world",
  "axis_length_m": 0.19,
  "arrow_length_m": 0.24,
  "sensors": [
    {
      "name": "poste_teste",
      "frame_id": "poste_teste_sensor",
      "mount": {"model": "orbit_anchor"},
      "mount_xyz_m": [0.0, 0.0, 0.50],
      "mount_rpy_deg": [0.0, 0.0, 0.0],
      "direction_from": {"model": "orbit_rover", "link": "segment_1"},
      "direction_to": {"model": "orbit_rover", "link": "segment_2"}
    }
  ]
}
```

Para experimentar no rover parado, use esse JSON como `sensors.json`
e execute só o comando do sensor, **sem** iniciar outro adaptador.
Consulte `/tether/poste_teste/angles_sensor_deg`.

Para um mundo
próprio com `SceneBroadcaster` no SDF, inicie o **adaptador uma só vez**
e depois o nó com seu JSON. Neste exemplo, `mundo_da_bancada` é o nome
do mundo e `sensors.json` é o arquivo adaptado na raiz do projeto:

```bash
# Terminal 1: com o mundo já aberto no Gazebo, exponha as poses no ROS 2.
ros2 run drone_sim garden_pose_bridge --ros-args -p pose_topic:=/world/mundo_da_bancada/pose/info
# Terminal 2: o mesmo tópico deve constar em pose_topic no JSON.
ros2 run drone_sim tether_angle_sensor --config "$PWD/sensors.json" --markers \
  --ros-args -r __node:=sensor_cabo_customizado
```

Sem interface, omita `--markers`; para desenhar os eixos, o mundo
precisa de `MarkerManager` na GUI. O sensor espera poses dos modelos no
mundo e poses dos links relativas aos modelos, na mesma mensagem
`TFMessage`. O adaptador já fornece esse formato no Garden. Não use
`/tf` como entrada; ele é uma **saída** do sensor neste fluxo. A configuração
do poste `catenary_post` funciona com o [cenário X500/PX4 do README](../README.md#run-the-30-link-x500-scenario);
para substituir o JSON padrão desse cenário, passe
`angle_sensor_config:="$PWD/sensors.json"` a `ros2 launch drone_sim start_post.launch.py`.
Apesar do nome, esse launch usa **X500 e poste-âncora**, não dois postes estáticos.

## 3. Reproduzir os ensaios do rover

Na raiz do projeto, com o ambiente carregado, **encerre a checagem
anterior** (Ctrl+C nos terminais correspondentes). Execute os testes abaixo
**um por vez**, na mesma sessão gráfica com `DISPLAY` disponível. O
gravador inicia e encerra o cenário sozinho; não abra outro Gazebo para o
mesmo teste. A pasta datada evita sobrescrever os resultados.

```bash
campanha="results/rover-campaign/run_$(date +%Y%m%d_%H%M%S)"
gravador=src/drone_sim/scripts/record_rover_experiment.py

# Volta de controle sem cabo
python3 "$gravador" "$campanha/unloaded" orbit --case unloaded

# Quatro voltas com cabo: duas alturas e dois modos de orientação
python3 "$gravador" "$campanha/fixed_symmetric" orbit --case symmetric --heading fixed
python3 "$gravador" "$campanha/fixed_asymmetric" orbit --case asymmetric --heading fixed
python3 "$gravador" "$campanha/tangent_symmetric" orbit --case symmetric --heading tangent
python3 "$gravador" "$campanha/tangent_asymmetric" orbit --case asymmetric --heading tangent

# Testes numerados com cabo e mastro assimétricos
python3 "$gravador" "$campanha/near_taut" near_taut
python3 "$gravador" "$campanha/floor_contact" floor_contact
python3 "$gravador" "$campanha/ellipse" ellipse
printf 'Resultados: %s/%s\n' "$PWD" "$campanha"
```

| Caso | O que conferir |
| --- | --- |
| Órbitas | Uma volta de raio 2,30 m. `fixed`: frente em +X do mundo. `tangent`: frente acompanha o movimento. Caso simétrico: 30 elos, 2,40 m e fixações a 0,50 m do piso. Assimétrico: 32 elos, 2,56 m e fixação no rover a 1,20 m do piso. |
| Teste 1 (`near_taut`) | Três paradas a 2,30, 2,42 e 2,44 m da âncora, com orientação fixa. |
| Teste 2 (`floor_contact`) | Nove paradas: 2,30 → 2,00 → 1,80 → 1,70 → 1,60 m e volta. A referência anterior detectou contato perto de 1,71 m. |
| Teste 3 (`ellipse`) | Uma elipse com semieixos de 2,30 e 1,95 m e yaw de −60° a +60° independente do deslocamento. Não se espera contato com o piso. |

O gravador salva `experiment.mp4` e `motion.csv`. Com cabo, também
salva `measurements.csv` (ângulos e poses sincronizados). Os Testes 2
e 3 incluem `contacts.csv` com eventos físicos de contato; no Teste 3,
espera-se apenas o cabeçalho nesse arquivo. Se uma execução falhar,
confira `gazebo.log`, `measurements.log` ou `ffmpeg.log` na pasta do caso.
Se não houver X11, ainda é possível verificar a simulação e os tópicos
sem gravar vídeo, por exemplo:

```bash
ros2 launch drone_sim rover_orbit.launch.py gui:=false tether:=true tether_case:=asymmetric motion_mode:=ellipse csv_path:=/tmp/rover-ellipse-motion.csv
```

Esse comando alternativo grava apenas o CSV de movimento. Use Ctrl+C para
encerrar depois que a trajetória terminar.

## 4. Gerar os gráficos no MATLAB

Abra o MATLAB na raiz do projeto. Na primeira linha abaixo, escolha a
pasta datada mostrada pelo terminal; o restante usa **os dados recém-gravados**:

```matlab
campanha = uigetdir(fullfile(pwd, 'results', 'rover-campaign'), 'Selecione a pasta run_...');
assert(~isequal(campanha, 0), 'Nenhuma campanha selecionada.');
addpath('MATLAB')
evaluate_rover_near_taut(fullfile(campanha, 'near_taut'))
evaluate_rover_floor_contact(fullfile(campanha, 'floor_contact'))
evaluate_rover_ellipse(fullfile(campanha, 'ellipse'))
```

Rode só as linhas dos casos que já executou. Para uma órbita com cabo
(exemplo: assimétrica com orientação tangente):

```matlab
pasta = fullfile(campanha, 'tangent_asymmetric');
saida = fullfile(pasta, 'matlab');
if ~isfolder(saida), mkdir(saida); end
plot_rover_orbit_tracking(fullfile(pasta, 'motion.csv'), fullfile(saida, 'orbit.pdf'), 2.30, true)
evaluate_rover_tether(fullfile(pasta, 'measurements.csv'), saida)
```

Para a órbita sem cabo, use apenas `plot_rover_orbit_tracking`, com a
pasta `unloaded`. Os gráficos ficam na subpasta `matlab` de cada caso.
No Teste 2, não compare com uma catenária livre durante o contato com o
solo: nesse trecho, a orientação do elo terminal é a verificação
geométrica do sensor. As diferenças para a catenária nos trechos livres
incluem diferença de modelo, não apenas erro de sensor.
