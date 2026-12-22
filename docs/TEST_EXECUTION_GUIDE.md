# Execucao do sensor de orientacao do tether

## Preparacao

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
bash src/pacote_do_drone/models/build_tether_angle_sensor.sh
colcon build --symlink-install --packages-select pacote_do_drone
source install/setup.bash
```

## PX4 + Gazebo

No terminal 1:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pacote_do_drone start_px4.launch.py terminal:=current
```

O launch regenera o cabo, compila o sensor, sincroniza os modelos no checkout
PX4 e exporta o caminho do plugin antes de iniciar o SITL.

No terminal 2, acompanhe a tangente e os angulos:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /cabo/drone/t_hat_world
ros2 topic echo /cabo/drone/t_hat_body
ros2 topic echo /cabo/drone/azimuth_body
ros2 topic echo /cabo/drone/elevation_body
```

Monitor resumido:

```bash
ros2 run pacote_do_drone sensores
```

Diagnostico:

```bash
ros2 topic echo /cabo/drone/sensor_status
ros2 topic hz /cabo/drone/angles_body
```

## Campanha cardinal reproduzivel

Este comando executa N, S, E, W e o teste de compensacao de atitude em
instancias isoladas e sem interface grafica:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
python3 tools/validate_tether_angle_cardinals.py
```

Os resultados sao gravados em:

```text
results/tether_angle_cardinal_20261009/
```

## Encerramento

No console `pxh>`:

```text
shutdown
```

Se necessario, encerre o launch com `Ctrl+C` no terminal 1.

## Validacao estatica da catenaria

O Gazebo e a baseline congelada. Os comandos abaixo apenas leem poses e rodam
MATLAB; eles nao escrevem nos modelos.

Terminal 1, inicie PX4 + Gazebo normalmente:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pacote_do_drone start_px4.launch.py terminal:=current
```

Espere o sistema estabilizar. No terminal 2, capture e analise:

```bash
cd /home/lima/codes/ic/drone-cabo
./tools/run_tether_catenary_validation.sh baseline
```

Para uma pose cardinal que ja tenha sido atingida e estabilizada pela
simulacao, use exatamente o mesmo comando com o rotulo correspondente:

```bash
./tools/run_tether_catenary_validation.sh n
./tools/run_tether_catenary_validation.sh s
./tools/run_tether_catenary_validation.sh e
./tools/run_tether_catenary_validation.sh w
```

O rotulo nao move o veiculo. Ele identifica a captura; o posicionamento deve
ser realizado pelo controlador/PX4 para nao adulterar a baseline.

Para reprocessar uma captura sem executar novamente o Gazebo:

```bash
python3 tools/analyze_tether_catenary_validation.py \
  --run-dir results/tether_catenary_validation/<caso_data>
```

Cada pasta contem `configuration.json`, `gazebo_chain.csv`,
`matlab_chain.csv`, `angles.json`, `metrics.json`, `comparison_3d.png`,
`angle_comparison.png` e `matlab.log`. O analisador interrompe com erro caso
algum hash da baseline mude entre captura e pos-processamento.

## Caso estatico isolado Gazebo x MATLAB

Este teste usa somente ground, o tether atual e dois pontos fisicos. Ele nao
inicia PX4, drone ou rover e nao modifica o modelo do cabo.

Execucao completa headless, incluindo build do plugin do fixture, espera,
captura, MATLAB, metricas e grafico:

```bash
cd /home/lima/codes/ic/drone-cabo
./tools/run_static_catenary_validation.sh \
  results/static_catenary/minha_execucao
```

Execucao grafica:

```bash
cd /home/lima/codes/ic/drone-cabo
bash tools/build_static_catenary_fixture.sh
export GZ_SIM_RESOURCE_PATH="$PWD/src/pacote_do_drone/models/models_sim:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
gz sim -r scenarios/static_catenary/world.sdf
```

Em outro terminal, depois da rampa de 30 s simulados:

```bash
cd /home/lima/codes/ic/drone-cabo
python3 tools/record_static_tether_geometry.py \
  --run-dir results/static_catenary/captura_manual
python3 tools/analyze_static_catenary.py \
  --run-dir results/static_catenary/captura_manual
```

Os artefatos sao `configuration.json`, `gazebo_chain.csv`,
`matlab_chain.csv`, `gazebo_angles.json`, `matlab_angles.json`, `metrics.json`,
`catenary_comparison_3d.png`, `gazebo.log` e `matlab.log`.

O resultado de referencia atual e
`results/static_catenary/final_diagnostic_20261010`. Ele confirma ausencia de
aborto DART, mas nao equilibrio: movimento maximo de `2.791 mm`, endpoint a
`10.392 mm` do alvo e fixture saturado em `6 N`. Consulte
`scenarios/static_catenary/README.md` antes de interpretar as diferencas.

### Preflight da fixacao mecanica obrigatoria

O comando abaixo testa o fixture com `ball` nos dois terminais e interrompe a
campanha antes da coleta caso os pontos fisicos nao estejam fixos:

```bash
cd /home/lima/codes/ic/drone-cabo
./tools/run_static_tether_validation.sh
```

Para nomear explicitamente a pasta, que nao pode existir previamente:

```bash
./tools/run_static_tether_validation.sh \
  results/static_tether_validation/minha_execucao
```

Na baseline atual o retorno esperado e `2` (`FAIL`). Consulte:

```bash
cat results/static_tether_validation/minha_execucao/fixture_verification.json
cat results/static_tether_validation/minha_execucao/gazebo.log
```

O preflight verifica automaticamente:

```text
anchor joint e drift
upper terminal e drift
erro de segunda parentalidade do DART
slack geometrico L - distancia(endpoint)
hashes do modelo validado
```

Enquanto `collection_authorized=false`, nao execute fitting de `T0`, nao gere
CSV de forma e nao interprete a ponta livre como se estivesse ligada ao
mastro. A evidencia atual esta em
`results/static_tether_validation/mechanical_required_20261011_r2`.

