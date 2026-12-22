# Teste dos sensores de ângulo em voo com o X500

Decolagem, hover e pouso, sem vento nem trajetória horizontal comandada.
O X500 substitui o rover; a outra ponta fica presa ao poste do cenário
`start_post`. O cabo existente tem 30 elos de 8 cm (2,4 m), com massa
distribuída de 96 g, sem contar os terminais.

## Execução

**Terminal 1: preparação e simulação.** O PX4 SITL já deve estar compilado
em `px4/PX4-Autopilot`. O launch gera o cabo.

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
colcon --log-base log/drone-sim build --base-paths src/drone_sim \
  --build-base build/drone-sim --install-base install/drone-sim \
  --symlink-install --packages-select drone_sim
source install/drone-sim/local_setup.bash
ros2 launch drone_sim start_post.launch.py
```

Para rodar sem interface gráfica, acrescente `gui:=false`. Espere
`Ready for takeoff!` antes de comandar o voo.

**Terminal 2: gravador.** Comece a gravação com o drone no solo. O diretório
de saída precisa ser novo. A duração é em segundos de simulação.

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
OUT="results/x500_tether_angles/flight_$(date +%Y%m%d_%H%M%S)"
python3 src/drone_sim/scripts/check_x500_tether_angles.py "$OUT" --duration 75
```

**Terminal 3: decolagem e pouso no PX4 SITL.** Use estes comandos sem outra
instância PX4 rodando. A pasta mais recente `build/px4-post-*/` deve
coincidir com o caminho `Scenario:` do Terminal 1.

```bash
cd /home/lima/codes/ic/drone-cabo
PX4_BIN="$PWD/px4/PX4-Autopilot/build/px4_sitl_default/bin"
PX4_RUN="$(ls -td build/px4-post-*/ | head -n 1)"
cd "$PX4_RUN"
"$PX4_BIN/px4-listener" vehicle_local_position -n 1
"$PX4_BIN/px4-param" set MIS_TAKEOFF_ALT 1.85
"$PX4_BIN/px4-commander" takeoff
```

`1.85` é o valor usado nesta campanha; não é a altura esperada acima do
piso no Gazebo. Na tentativa com `0.90`, o estimador indicava cerca de
1,2 m acima de sua origem local ainda no solo, e o drone subiu apenas
0,16 m no mundo. Não foram modificados ganhos nem configurações
persistentes do projeto.

Após a subida, deixe o veículo pairar pelo menos cinco segundos e pouse
antes de terminar a captura. Aguarde `Standby` antes de fechar o Terminal 1.

```bash
"$PX4_BIN/px4-commander" status
"$PX4_BIN/px4-commander" land
# Depois de o Gazebo indicar pouso:
"$PX4_BIN/px4-commander" status
```

**Conferência dos tópicos** (terminal com os mesmos `source`):

```bash
ros2 topic echo /tether/drone/angles_sensor_deg --qos-reliability best_effort
ros2 topic echo /tether/anchor/angles_sensor_deg --qos-reliability best_effort
```

## Resultados e interpretação

Em cada amostra sincronizada, `vector.x` é o azimute,
`atan2(y,x)`, e `vector.y` é a elevação, `atan2(-z,hypot(x,y))`, ambos
em graus no frame local do respectivo sensor. A tangente aponta para o
interior do cabo em cada ponta. A referência independente da publicação
usa o eixo longitudinal do elo terminal (`+X` do primeiro elo no drone,
`-X` do último na âncora), rotacionado para o frame local. Não usa a
linha reta entre as extremidades nem a força.

O CSV contém pose, azimutes e elevações, referências e erros, em tempo
simulado. O resumo separa as amostras pelo ganho de altura de 20 cm e
permite avaliar uma janela de cinco segundos escolhida no CSV:

```bash
# No Terminal 2, depois da gravação. Ajuste 25 ao tempo do seu hover no CSV.
python3 src/drone_sim/scripts/check_x500_tether_angles.py "$OUT" \
  --summarize-only --hover-start 25
```

Na captura de referência (`results/x500_tether_angles/hover/`), em 25–30 s,
o `z` no Gazebo ficou entre 0,96 e 1,11 m, a excursão horizontal foi
0,10 m e os máximos de roll/pitch foram 0,47°/0,78°. Em voo, o erro
angular vetorial RMS foi 0,00018° no drone e 0,000049° na âncora; o maior
intervalo entre amostras foi 36 ms. No hover, a elevação média foi 73,33°
no drone e 9,46° na âncora.

Isso verifica a consistência da medição com a geometria simulada, não a
fidelidade da catenária nem a precisão de um sensor real. O poste também
se moveu até 1,6 cm durante a captura inteira; a referência usa a pose
medida do poste, sem supor que ele seja perfeitamente imóvel.

## Ensaio lateral com heading fixo

O X500 sai de um hover, visita `+0,55 m` e `−0,55 m` no eixo Y do
Gazebo e volta ao centro. O centro é a pose medida no hover inicial.
O script mantém as referências de X, Z e yaw, limita a rampa lateral a
0,16 m/s de simulação e marca cinco segundos em cada ponto após a chegada.
O pouso é automático no fim. É um teste de **dois quadrantes**, não
uma órbita ou validação cardinal completa.

1. Inicie o mesmo cenário no Terminal 1. Este teste usa `pymavlink`,
   sem agente DDS. No ambiente atual, confira com
   `python3 -c 'import pymavlink'`. Use apenas uma instância local de PX4;
   não rode outro cliente que ocupe a porta UDP 14540.
2. No Terminal 2, após carregar o workspace, inicie o gravador:

```bash
OUT=results/x500_tether_angles/lateral_manual
# Use outro nome neste bloco e no próximo se o diretório já existir.
python3 src/drone_sim/scripts/check_x500_tether_angles.py "$OUT" --duration 105
```

3. Em outro terminal, inicie o script lateral. Ele espera a decolagem e
   só solicita Offboard depois de detectar hover:

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
python3 src/drone_sim/scripts/fly_x500_tether_lateral.py \
  results/x500_tether_angles/lateral_manual/phases.json
```

4. No Terminal 3 das instruções de voo acima, execute os comandos de
   decolagem. Não envie `land` durante a sequência normal. Confira
   `Standby` após o pouso; se interromper o teste e o veículo continuar
   armado, solicite `"$PX4_BIN/px4-commander" land`.
5. Quando os dois scripts terminarem, consulte `summary.json` na pasta da
   captura. Se o gravador terminou antes do script de voo, regenere:

```bash
python3 src/drone_sim/scripts/check_x500_tether_angles.py "$OUT" --summarize-only
```

Resultado de referência (`results/x500_tether_angles/lateral_attempt1/`):

| Patamar | Y médio (m) | Azimute drone | Elevação drone | Azimute âncora | Elevação âncora |
|---|---:|---:|---:|---:|---:|
| +Y | +0,55 | −17,42° | 73,08° | +157,71° | 9,43° |
| −Y | −0,45 | +16,53° | 70,13° | −167,79° | 9,36° |

Os quatro patamares foram gravados integralmente em dois voos, ambos
com pouso, desarme e sem failsafe. A variação máxima de yaw foi 0,20°
no primeiro e 0,41° na [repetição](../results/x500_tether_angles/lateral_repeat/summary.json).
A maior distância entre terminais foi 2,07 m, deixando 0,33 m de folga geométrica em relação aos
2,40 m de cabo. Isso não é uma medição de tensão. O erro RMS em relação
ao eixo terminal permaneceu em cerca de 0,00018° no drone e 0,000049° na
âncora. A mudança de sinal perto de ±180° é a transição normal entre os
dois quadrantes da âncora. Os sinais se repetiram no segundo voo, mas
os valores de azimute mudaram: a tangente local pode variar com a forma
e o histórico do cabo, mesmo sob deslocamentos comandados iguais.

## Teste isolado da colisão do poste e forças nas pontas

No Terminal 1, use `post_collision:=false` para gerar uma cópia do poste
sem seu elemento de colisão. O poste continua visível. O SDF do mundo
(incluindo a junta a 0,1515 m) e o SDF do cabo são idênticos aos do
controle; o cabo continua colidindo com o solo.

```bash
ros2 launch drone_sim start_post.launch.py post_collision:=false
```

Para o controle, use `post_collision:=true` (padrão) e rode a sequência
lateral anterior. Para diagnosticar a variante desligada, inicie o
gravador antes do launch, pois a janela útil pode ser curta.

```bash
# Com o ROS 2 e workspace carregados:
ros2 topic echo /tether/root_wrench --once  # drone, joint_1
ros2 topic echo /tether/tip_wrench --once   # âncora, tip_joint
```

O gravador salva o vetor de força bruto em `*_wrench.csv` e calcula a
componente axial com sinal em `*_tension.csv`. Os wrenches usam o frame
do elo filho. No drone, a projeção é em +X de `segment_1`. Na âncora, o
eixo do último segmento voltado para o interior do cabo é expresso em
`tether_tip`; o sinal é invertido porque o sensor mede a força do
filho no pai. Positivo indica tração; a norma da força não distingue
tração de carga transversal.

| Colisão do poste | Resultado | Amostras brutas por ponta |
|---|---|---:|
| Ligada | Voo lateral, pouso e desarme | 3.751 |
| Desligada | Três abortos do DART antes de decolar; captura parcial de 4,416 s | 228 |

Com a colisão ligada, as médias axiais nos patamares +Y e −Y foram
0,78/0,80 N no drone e 0,30/0,33 N na âncora. Sem colisão, o DART
abortou em `BoxedLcpConstraintSolver::solveConstrainedGroup` com
`isSymmetric(...)`, sem mudar parâmetros físicos. Não há comparação
em hover entre as duas condições: a captura sem colisão é um
transitório no solo e não comprova que havia força de apoio no poste
no teste original.

No MATLAB, a partir da raiz do repositório:

```matlab
addpath("MATLAB");
plot_x500_tether_lateral("results/x500_tether_angles/post_collision_on", true);
plot_x500_tether_lateral("results/x500_tether_angles/post_collision_off", true);
```

Cada chamada salva `x500_tether_lateral.png` no diretório correspondente.

## Duas voltas em torno da âncora

Use a configuração original (colisão do poste ligada). O X500 decola
no ponto habitual, aproxima-se da circunferência e executa uma volta
anti-horária a 0,95 m, vista de cima no Gazebo. No fim da primeira volta,
desce para 0,73 m e executa uma volta horária. O raio comandado é
1,05 m, a velocidade tangencial de referência é 0,18 m/s e o heading
fica fixo nas duas voltas. O script retorna ao ponto inicial de hover
no plano e solicita pouso. O centro é a pose inicial da âncora medida
pelo Gazebo, não a origem global.

No Terminal 1 use `ros2 launch drone_sim start_post.launch.py`.
No Terminal 2, com o ambiente do guia carregado:

```bash
OUT=results/x500_tether_angles/orbit_manual
python3 src/drone_sim/scripts/check_x500_tether_angles.py "$OUT" --duration 150
```

Em outro terminal, carregue o mesmo ambiente e execute:

```bash
python3 src/drone_sim/scripts/fly_x500_tether_orbit.py \
  results/x500_tether_angles/orbit_manual/phases.json
```

Use um diretório novo em ambos os comandos a cada voo. Com o script
aguardando, execute os comandos de decolagem do Terminal 3, usando
`MIS_TAKEOFF_ALT=1.85` apenas como parâmetro de decolagem do PX4.
As referências de 0,95 e 0,73 m são aplicadas depois que o drone entra
em Offboard. Não envie o comando de pouso durante a sequência normal.
Cada volta termina depois que a pose medida completa 360°. O resumo
informa altura, raio, força e erro dos sensores em cada trecho.

No MATLAB, para visualizar a captura de referência salva neste projeto:

```matlab
addpath("MATLAB");
plot_x500_tether_lateral("results/x500_tether_angles/orbit_closed", true);
```

O script reconhece os trechos orbitais em `phases.json` e gera os gráficos
`x500_tether_orbit_path.png` e `x500_tether_orbit_signals.png`.

Na captura `orbit_closed`, as voltas medidas foram +360,23° e −360,08°,
com retorno, pouso e desarme sem failsafe. A variação de yaw foi de até
0,30°. O raio ficou a 0,07 m e 0,09 m RMS da referência. A altitude
variou entre 0,85–1,23 m na primeira volta e 0,70–0,94 m na segunda;
as médias foram 1,03 m e 0,84 m. A referência ficou constante em cada
volta, mas a altura medida não.

A distância máxima entre os terminais durante as voltas foi 1,63 m,
para 2,40 m de cabo. As forças axiais médias no drone foram 0,65 e
0,55 N; na âncora, 0,087 e 0,040 N. A maior norma de força na âncora
chegou a 2,89 N na primeira volta, enquanto a componente axial máxima
foi 0,64 N. Portanto, não se deve interpretar esse pico de força como
2,89 N de tração axial nem atribuí-lo à colisão sem medir o contato.
