# Rover: RTF e estabilidade do DART por número de elos

Primeira campanha dinâmica após a bancada estática. O controle, as trajetórias
e as colisões do rover/cabo não mudam. Só mudam a discretização e,
explicitamente na segunda campanha, a convenção dos frames iniciais.

- Simétrico: 2,40 m, 96 g distribuídos, apoios a 0,50 m.
- Assimétrico: 2,56 m, 102,4 g distribuídos, apoios a 0,50 m e 1,20 m.
- São mantidos a massa linear de 0,04 kg/m, o raio de órbita de 2,30 m,
  o passo de 1 ms, o mastro, os ganhos e a configuração de contato.

## Reproduzir

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
colcon --log-base log/drone-sim build --base-paths src/drone_sim \
  --build-base build/drone-sim --install-base install/drone-sim \
  --symlink-install --packages-select drone_sim
source install/drone-sim/local_setup.bash
ulimit -c 0
bench=src/drone_sim/scripts/rover_link_benchmark.py
run="results/rover_sweep_$(date +%Y%m%d_%H%M%S)"
python3 "$bench" "${run}_original" --links 30 60 90 --cases fixed_symmetric
python3 "$bench" "${run}_neutral" --links 30 60 90 --neutral-frames --cases fixed_symmetric
```

A primeira linha de teste retorna status diferente de zero se houver
aborto, mas mantém o CSV, `stats.jsonl`, `gazebo.log` e o resumo.
A segunda usa a correção de frames validada na bancada: rotações
iniciais ficam na geometria, inércia e nos eixos; as poses dos links
começam sem rotação. O comando acima repete a órbita simétrica em todas
as resoluções. Sem `--cases`, o gravador roda as quatro órbitas, o caso
quase esticado, o contato com o solo e a elipse; isso leva mais tempo.
Use `--resume` com a mesma pasta e opções para completar casos ainda
não executados. Não requer GUI nem grava vídeo.

RTF durante o movimento = `ΔsimTime / ΔrealTime` de
`/world/rover_orbit/stats`, usando a janela registrada pelo controlador.
O servidor roda sem limite deliberado de 1×, um teste por vez. O RTF
inclui os custos de publicação de poses, controle, sensores de ângulo e
registro, e não é diretamente comparável ao da bancada sem ROS.
Em aborto antes de haver intervalo de medição, o RTF fica ausente;
ausência não significa zero. As execuções não são réplicas estatísticas.

Com 30 elos, a órbita original completou 360,03° com RTF 2,51×. Com 60
e 90, o processo do Gazebo retornou `-6` antes do primeiro movimento:
`Joint::setTransformFromParentBodyNode` → `verifyTransform(_T)`.
O launch pode retornar zero após encerrar os processos; por isso a
classificação usa também o log do servidor.

Os CSVs de ângulos com frames neutros continuam sendo comparados ao eixo
físico do cilindro, não ao +X do novo frame do elo. O arquivo
`world/segment_axes.json` registra essa calibração. A medição ROS do
sensor continua usando as posições dos pontos terminais.

## Resultado da órbita simétrica com heading fixo

Uma execução por resolução, com raio de 2,30 m e velocidade de
referência de 0,15 m/s. RTF calculado durante aproximadamente 100 s
simulados de movimento.

| Elos | Frames originais | RTF original | Frames neutros | RTF neutro | Ângulo percorrido com frames neutros |
|---:|---|---:|---|---:|---:|
| 30 | Completa | 2,51 | Completa | 2,11 | 360,01° |
| 60 | Aborto DART no startup | — | Completa | 1,27 | 360,03° |
| 90 | Aborto DART no startup | — | Completa | 0,93 | 360,02° |

Com frames neutros, os sensores publicaram amostras sincronizadas de
ambas as pontas nas três voltas (3.005, 3.947 e 3.537 amostras).
O erro radial máximo observado foi 0,03 / 2,52 / 3,01 cm, respectivamente.
A 90 elos, o cenário não sustentou tempo real nesta execução.

Com 30 elos e frames neutros também completaram a órbita assimétrica
com heading fixo (RTF 3,12) e a órbita simétrica com heading tangente
(RTF 2,09), sem abortos. A matriz completa não foi executada:
faltam os casos restantes nas três resoluções e os testes com X500.
As diferenças entre geometrias ou execuções isoladas não devem ser
interpretadas como efeito exclusivo do número de elos.

Dados: `results/rover_link_sweep_pilot/summary.json` (original) e
`results/rover_link_sweep/summary.json` (frames neutros). Cada caso
tem seu próprio `gazebo.log` e `stats.jsonl`.
