# X500: duas órbitas com 30, 60 e 90 elos

Ensaio no Gazebo Garden/DART com PX4 SITL, colisão do poste ligada e
frames iniciais dos segmentos neutros. Mantém as propriedades do cabo
e os pontos de fixação: 2,40 m, 96 g de massa distribuída, sem contar os
adaptadores, e passo de física de 4 ms. Não foram alterados os ganhos.

A missão decola, aproxima-se do círculo de raio 1,05 m, executa uma
volta anti-horária a 0,95 m e outra horária a 0,73 m, com heading fixo,
retorna e pousa. As alturas referem-se ao frame global do Gazebo.
Cada volta precisa atingir 360° de deslocamento angular medido.

Desde 2026-12-21, a junta terminal do cabo (`tip_joint`) é `ball`, sem
limites, por padrão neste cenário. Os resultados abaixo, em
`results/x500_link_sweep*`, usaram a junta `universal` de ±40°. Para
reproduzi-los, acrescente `--tip-joint-type universal`. A campanha com
`ball` está em `results/x500_link_sweep_ball_20261221_202420`; veja
`docs/X500_ANCHOR_DART_HANDOFF.md`.

## Reprodução

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
colcon --log-base log/drone-sim build --base-paths src/drone_sim \
  --build-base build/drone-sim --install-base install/drone-sim \
  --symlink-install --packages-select drone_sim
source install/drone-sim/local_setup.bash
ulimit -c 0
OUT="results/x500_orbits_$(date +%Y%m%d_%H%M%S)"
python3 src/drone_sim/scripts/x500_link_benchmark.py "$OUT" --links 30 60 90
```

O PX4 SITL já deve estar compilado. A campanha usa um processo PX4 por
vez e o mesmo endpoint MAVLink local de outros testes do X500; não rode
outro SITL ou outro cliente ocupando a porta 14540. A preparação de cada
caso gera uma cópia do modelo, sem alterar os defaults dos launches.

## Evidências e interpretação

Em cada pasta, `launch.log` e `gazebo_px4.log` preservam as mensagens do
servidor; `flight.log` preserva saídas do script. `stats.jsonl` contém as
estatísticas do Gazebo e `capture/` contém pose, ângulos, wrenches e
forças projetadas na direção física dos elos terminais. O driver salva
`summary.json` mesmo quando um caso não completa. Os intervalos com RTF
incluem somente a parte efetivamente percorrida de cada volta. Um RTF
de uma volta parcial não equivale ao de uma missão completa.

Ao contrário do benchmark sem limitação do rover, o X500 mantém o
alvo de RTF 1,0 da simulação PX4. O relógio do simulador pode correr
mais devagar que o real; na repetição, o limite de espera do heartbeat
MAVLink foi ampliado de 2,5 para 10 s de relógio, além dos limites de
espera da missão. Isso não altera o controlador ou a física.

Os plots são gerados com:

```bash
PYTHONPATH=/usr/lib/python3/dist-packages PYTHONNOUSERSITE=1 \
  /usr/bin/python3 src/drone_sim/scripts/plot_x500_link_benchmark.py \
  results/x500_link_sweep docs/rover_tether_validation/figures \
  --followup results/x500_link_sweep_followup
```

O gráfico seleciona o voo que completou a missão ou cobriu mais voltas
por resolução. As falhas das outras tentativas continuam registradas.
