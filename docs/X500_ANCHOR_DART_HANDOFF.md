# Handoff: travamento na ancora e aborto do DART

## Contexto e reproducao

Em 2026-12-21, no workspace `/home/lima/codes/ic/drone-cabo`, branch
`dev-rogerio`, HEAD `8437ee0` mais mudancas locais. PX4 SITL `1555f2bd22`,
Gazebo Garden 7.9.0, gz-physics 6.7.0, DART 6.12.1. Baseline:
X500, 30 elos de 8 cm, 2,40 m, frames neutros, passo de 4 ms, colisao
do poste e do solo ligadas. Orbita: raio 1,49 m, Z 1,55 m, 0,18 m/s,
heading fixo. O problema tambem apareceu antes a 1,47 m.

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
python3 src/drone_sim/scripts/x500_link_benchmark.py \
  "results/x500_anchor_diagnostics_$(date +%Y%m%d_%H%M%S)" \
  --links 30 --orbit-localization --altitude 1.55 --anchor-diagnostics
```

Nao deixe outra instancia do PX4 em execucao (MAVLink usa UDP 14540).
O teste A/B acrescenta `--tip-joint-limit 60`, equivalente a passar
`tip_joint_limit_deg:=60` ao launch grafico. Nao altera o padrao de 40 graus.
Para capturar contatos manualmente, ligue `post_contact_sensor:=true` no
launch, mantendo a colisao do poste. O Gazebo publica em:

```text
/world/default/model/catenary_post/link/base_link/sensor/post_contacts/contact
/world/default/model/x500_tethered/joint_state
```

O benchmark grava ambos via `gz topic --force-version 12 -e
--json-output`, alem de `capture/measurements.csv` e `gazebo_px4.log`.
Os relogios sao simulados: converta `header.stamp` para ns e subtraia o
`start_ns` de `capture/phases.json`. O JSON usa `sec` como string ou
omite o campo quando zero. Pule linhas nao JSON do Gazebo.

## Evidencia

| Execucao (dentro de `results/`) | Curso `tip_joint` | Aborto | Evidencia |
|---|---:|---:|---|
| `localization_orbit_gui_IJWoRz/capture` | +/-40 deg | 104,1 deg / 16,3 s | Azimute da ancora ficou em -113,58 deg durante pelo menos 4,3 s. Sem registro direto de juntas/contatos. |
| `x500_anchor_diagnostics_20261221_195126/n30` | +/-40 deg | 97,0 deg / 15,28 s | `tip_joint` nos dois batentes aos 11,52 s; `joint_30` atinge -30 deg imediatamente antes do aborto. Topico de contato incorreto neste ensaio, ignore o arquivo de contatos. |
| `x500_anchor_diagnostics_20261221_195240/n30` | +/-40 deg | 93,3 deg / 14,93 s | `tip_joint` nos dois batentes aos 11,26 s. Ultima amostra: (+40,11, -40,00) deg; `joint_30` (14,88, -30,01) deg. Dos 12 s ao aborto, azimute da tangente ao redor de -113,48 deg com variacao inferior a 0,01 deg. |
| `x500_anchor_tip60_20261221_195428/n30` | +/-60 deg | 89,0 deg / 14,58 s | A tangente continuava acompanhando a orbita sem o patamar prolongado. Ambos os eixos de `tip_joint` alcancaram o novo limite cerca de 0,14 s antes do aborto: (+60,08, -59,99) deg na ultima amostra. `joint_30` ainda estava longe dos seus batentes (2,05, -5,60) deg. |

Angulo de orbita vem da ultima fase gravada; tempo vem da ultima
amostra de telemetria, que pode ser posterior ao checkpoint de fase.
Nos dois ensaios com topico de contato validado, houve respectivamente
3.730 e 3.642 amostras na orbita, apenas com `post_collision` contra o
chao, ate a ultima amostra de junta. Nenhum contato cabo-poste, nem
com a esfera, foi registrado. No controle instrumentado, a folga
minima foi 17,9 cm, altura minima estimada do cabo 10,2 cm, e o PX4
ainda estava armado em Offboard, sem failsafe. O processo PX4 parou
porque o servidor do Gazebo abortou.

## Interpretacao e proxima acao

- Confirmado: os dois batentes terminais estavam ativos junto com o
  bloqueio de orientacao. Aumentar o curso removeu o patamar prolongado
  no trecho observado, mas o DART ainda abortou ao atingir os dois novos
  batentes. Os dados nao mostram contato cabo-poste, cabo totalmente
  esticado, perda de Offboard ou perda de sincronismo anterior ao aborto.
- Causa numerica imediata: assercao `isSymmetric(...)` em
  `BoxedLcpConstraintSolver.cpp:229`. Os logs incluem o bloco `A:`.
  Batentes simultaneos sao o gatilho mais provavel; ainda nao ha
  atribuicao de cada linha da matriz a uma restricao fisica. A presenca
  de contato poste-chao significa que nao se descarta sua contribuicao
  ao condicionamento global do solver.
- Nao confundir `tip_joint` (ultimo segmento -> `tether_tip`, dois
  eixos com limite +/-40 deg) com `tether_post_joint` (joint de mundo,
  entre `tether_tip` e o suporte, +/-30 deg no SDF). O publicador do
  modelo nao lista a junta de mundo. O log emite `No joint named
  [tether_post_joint] for modelID [1]`; o erro espacial do pivô em voo
  ficou abaixo de 2 micrometros, mas isso nao valida os limites, a raiz
  ou a entidade que aplica a restricao. O frame do poste observado
  tambem nao coincide exatamente com sua pose nominal; investigue a
  semantica do joint pai/filho antes de assumir um suporte ideal.
- Primeiro isolate a junta do cabo: teste A/B em uma copia de runtime,
  substituindo apenas `tip_joint` por `ball` sem `<axis>` / `<axis2>`.
  Preserve centro, massas, sensor `tip_force_sensor`, colisao e o joint
  de mundo. Confirme que o ForceTorque ainda publica e meca erro do
  pivô, contatos e `joint_30`. O modelo ja usa `ball` em `joint_1`, mas
  isso nao garante estabilidade nesta extremidade.
- Se ainda abortar, instrumente `tether_post_joint` por poses relativas
  ou por um sistema de diagnostico do Gazebo. Confira os frames
  compilados pelo SDFormat. Separe os dois mecanismos em um fixture
  passivo com poucos elos e excitacao de azimute lenta, antes de alterar
  `timestep`, damping ou o solver. Evite desligar a colisao do poste
  como primeira medida: essa variante ja abortou antes da decolagem.
- Criterio de fechamento: repetir a orbita pelo menos tres vezes,
  completar 360 graus, pousar/desarmar, sem perda de amostras, sem
  batente terminal prolongado, sem aborto e sem mover o pivô. Compare
  tambem a tensao e a folga minima com o controle de 40 graus.

Arquivos: `src/drone_sim/models/build_tether.py`,
`src/drone_sim/tether_package/parameters/tether_parameters_catenary.json`,
`src/drone_sim/models/models_sim/tethered_system/world.sdf`,
`src/drone_sim/launch/start_px4.launch.py`,
`src/drone_sim/launch/start_post.launch.py`,
`src/drone_sim/scripts/x500_link_benchmark.py`.

## Resultado do teste A/B com `tip_joint` tipo `ball` (2026-12-21)

Opcao nova, sem alterar o padrao (`universal`, +/-40 graus; o SDF gerado
sem a opcao e identico ao anterior): `"tip_joint_type": "ball"` nos
parametros de `build_tether.py`, `tip_joint_type:=ball` nos launches
`start_px4`/`start_post` e `--tip-joint-type ball` no benchmark. A junta
`ball` nao tem `<axis>`/`<axis2>` nem limites; centro, massas, colisao,
sensor `tip_force_sensor` e o joint de mundo foram preservados.

```bash
python3 src/drone_sim/scripts/x500_link_benchmark.py \
  "results/x500_anchor_tipball_$(date +%Y%m%d_%H%M%S)" \
  --links 30 --orbit-localization --altitude 1.55 --anchor-diagnostics \
  --tip-joint-type ball
```

| Execucao (dentro de `results/`) | Orbita | Aborto | Pouso/desarme | RTF | Erro radial RMS | Tracao media drone/ancora | Erro do pivo | Patamar de azimute na orbita |
|---|---:|---|---|---:|---:|---:|---:|---:|
| `x500_anchor_tipball_20261221_200449/n30` | 360,4 deg | nao | sim, sem failsafe | 1,00 | 2,3 cm | 0,91 / 0,28 N | 1,8 um | 0,36 s |
| `x500_anchor_tipball_20261221_200723_r2/n30` | 360,1 deg | nao | sim, sem failsafe | 1,00 | 2,5 cm | 0,91 / 0,28 N | 1,6 um | 0,42 s |
| `x500_anchor_tipball_20261221_200913_r3/n30` | 360,0 deg | nao | sim, sem failsafe | 1,00 | 2,6 cm | 0,90 / 0,28 N | 1,6 um | 1,00 s |

Controles para comparacao, no trecho percorrido antes do aborto: tracao
0,90 / 0,27 N (+/-40 graus) e 0,91 / 0,28 N (+/-60 graus); patamar de
3,66 s e 0,72 s. O ForceTorque da ponta publicou nos tres voos (cerca de
5.100 amostras). Todos os contatos registrados foram poste-chao; nenhum
contato cabo-poste. O patamar mais longo de cada voo ocorreu no pouso,
depois da orbita (53,2 s). Os patamares listados na tabela sao os que
ocorreram dentro da janela da orbita.

Interpretacao:

- O criterio de fechamento foi atendido nas tres repeticoes. Remover os
  batentes da `tip_joint` eliminou o aborto `isSymmetric`, sem alterar a
  tracao media no trecho comum. Isso reforca a hipotese de que os batentes
  simultaneos dos dois eixos da junta terminal disparam o problema no LCP.
  Ainda nao ha atribuicao linha a linha da matriz.
- `joint_30` ainda atinge o batente de +/-30 graus (|eixo 1| maximo de
  30,1 graus nas tres rodadas) sem abortar. Um batente isolado nao basta;
  o caso que falhou combina os dois eixos terminais saturados.
- Sem batentes, a direcao do ultimo elo em relacao a ponta chegou a 98-100
  graus. A elevacao na ancora (positiva para baixo) variou de 0 a 71 graus,
  em vez de ficar presa perto de 9 graus. Para comparar com a fixacao
  fisica, esse caso e mais representativo do cabo pendente. Os batentes
  reais da montagem devem ser modelados a partir de medidas, nao do
  +/-40 graus atual.
- Pendentes: confirmar se os 30/60/90 elos da campanha de orbita ainda
  completam com `ball`; e decidir se `ball` passa a ser o padrao ou se
  sera adotada uma rigidez ou batente suave calibrado no hardware.

## Campanha 30/60/90 elos com `ball` e mudanca de padrao (2026-12-21)

Mesma missao do relatorio (`docs/X500_LINK_BENCHMARK.md`): raio de 1,05 m,
volta anti-horaria a 0,95 m e horaria a 0,73 m, passo de 4 ms, sem
diagnostico de contato. Evidencia: `results/x500_link_sweep_ball_20261221_202420`.

| Elos | Volta | Curso | RTF | Erro radial RMS | Erro de altitude RMS | Tracao media drone/ancora | Elevacao media na ancora |
|---:|---|---:|---:|---:|---:|---:|---:|
| 30 | alta | 360,4 deg | 1,00 | 9,6 cm | 12,8 cm | 0,59 / 0,133 N | 53,9 deg |
| 30 | baixa | 360,1 deg | 1,00 | 5,8 cm | 10,6 cm | 0,51 / 0,093 N | 30,4 deg |
| 60 | alta | 360,7 deg | 0,95 | 14,4 cm | 12,9 cm | 0,64 / 0,088 N | 66,6 deg |
| 60 | baixa | 360,3 deg | 0,94 | 14,1 cm | 22,2 cm | 0,58 / 0,087 N | 57,3 deg |
| 90 | alta | 360,1 deg | 0,74 | 5,4 cm | 10,3 cm | 0,62 / 0,147 N | 56,9 deg |
| 90 | baixa | 360,0 deg | 0,36 | 3,9 cm | 7,1 cm | 0,52 / 0,083 N | 72,1 deg |

Os tres casos completaram as duas voltas, pousaram e desarmaram sem
failsafe e sem aborto, na primeira tentativa. Com a junta `universal`
de +/-40 graus, o caso de 60 elos abortou (`isSymmetric`) na primeira
tentativa e o de 90 so completou no follow-up. A elevacao na ancora
(positiva para baixo) deixou de ficar presa perto de 9 graus. Ha uma
rodada por resolucao; o erro radial maior com 60 elos ainda nao foi
investigado e pode ser variacao entre rodadas.

Decisao (usuario, 2026-12-21): `ball` passa a ser o padrao da
`tip_joint` no cenario X500/poste ate segunda ordem. Implementacao em
`start_px4.launch.py`, que tambem atende `start_post.launch.py`:

- sem argumentos, gera `tip_joint` tipo `ball`;
- `tip_joint_limit_deg:=N` implica `universal` com +/-N graus;
- `tip_joint_type:=universal` restaura o modelo anterior (+/-40 graus);
- `tip_joint_type:=ball` com `tip_joint_limit_deg` e recusado.

O padrao de `build_tether.py` e de `tether_parameters_catenary.json`
continua `universal`. Os ensaios do rover, da catenaria estatica e da
tracao pendente nao mudaram. Os nos manuais `tether_telemetry` e
`post_telemetry_collector` leem `axis1`/`axis2` da `tip_joint`; com `ball`,
esses valores nao tem significado. Use `tip_axis_*` de
`capture/measurements.csv`, que e o eixo do ultimo segmento no frame
da ponta. Os resultados X500 do relatorio LaTeX (secao
`sec:x500-link-sweep`) ainda descrevem a junta `universal`.

## Estado em 2026-12-21, noite: localizacao, execucao manual e pendencias

### Orbita de localizacao a 1,55 m com `ball`

Voo manual com GUI: `results/localization_orbit_gui_20261221_214704`
(30 elos, raio 1,49 m, Z 1,55 m, padrao `ball`). Completou 360,10 graus,
pousou e desarmou. Em 2.675 amostras, a folga minima foi 17,7 cm e o
limite inferior de distancia ao chao ficou positivo em todas (min.
7,9 cm). Comparacao com a unica orbita universal completa
(`results/x500_localization_orbit_repeat`, a 1,47 m; todas as tentativas
universais a 1,55 m abortaram):

| RMS | Universal, 1,47 m | Ball, 1,55 m |
|---|---:|---:|
| Catenaria, erro 3D | 1,171 m | 0,034 m |
| Trigonometrico, erro 3D | 1,097 m | 1,034 m |
| Ancora vs. catenaria ideal, az/el | 47,13 / 52,00 deg | 0,74 / 2,35 deg |
| Drone vs. catenaria ideal, az/el | 6,19 / 2,30 deg | 1,13 / 0,38 deg |

E um voo unico; repita pelo menos tres vezes antes de publicar. Na
orbita `ball`, a elevacao do sensor da ancora fica sistematicamente
cerca de 2 graus abaixo da catenaria (menos inclinada); a causa nao foi
investigada (candidatos: corda do primeiro elo de 8 cm, discretizacao).

MATLAB, calculo independente da catenaria (reproduz o Python com
diferenca de 1e-13 graus):

```matlab
addpath("MATLAB");
compare_localization_catenary_angles( ...
  ["results/localization_orbit_gui_20261221_214704", ...
   "results/x500_localization_orbit_repeat/n30/capture"], ...
  ["Ball, 1.55 m", "Universal, 1.47 m"]);
```

### Campanha baixa (raio 1,05 m, Z 0,95/0,73 m): cabo no chao

Na campanha `results/x500_link_sweep_ball_20261221_202420`, o limite
inferior de folga ao chao ficou entre -12 e -15 mm em 100% das
amostras de todas as voltas (margem de 13,5 mm), ou seja, parte do cabo
fica apoiada no chao perto da ancora. Nesse regime o sensor da ancora
mede o trecho apoiado, nao a direcao do drone. Nao use essa campanha
para validar a localizacao. O erro radial de 14 cm com 60 elos e os
saltos de angulo da ancora com 30 elos nao foram investigados.

### Mudancas de codigo nesta sessao (todas nao commitadas)

- `build_tether.py`: `tip_joint_type` (`universal`|`ball`); padrao do
  gerador continua `universal`.
- `start_px4.launch.py` / `start_post.launch.py`: `tip_joint_type`;
  padrao `ball` no cenario X500/poste; `tip_joint_limit_deg` implica
  `universal`. O launch grava `build/px4-post-*/ros_domain_id` e mostra
  `ROS_DOMAIN_ID=` na linha `Scenario:`.
- `x500_link_benchmark.py`: `--tip-joint-type`.
- `check_x500_tether_angles.py`: `--runtime DIR|latest` copia
  `segment_axes.json` do cenario quando os nomes dos segmentos batem com
  o cabo vivo e descarta amostras antes disso. `require_matching_ros_domain()`
  aborta com `ROS_DOMAIN_ID mismatch` se o PX4 em execucao usa outro
  dominio (checado ate chegarem dados).
- `fly_x500_tether_lateral.py` (base de hover/orbita): mesma checagem de
  dominio na partida; enquanto espera o hover, imprime a cada 10 s a
  condicao que falta.
- `MATLAB/compare_localization_catenary_angles.m`: novo.
- `MATLAB/plot_localization_3d.m`: novo. Recalcula em MATLAB a
  localizacao por catenaria a partir dos dois angulos medidos e de L
  (bate com o Python em 1e-15 m) e plota em 3D: verdade do Gazebo,
  estimativas por catenaria e trigonometrica, segmentos de erro, e o
  cabo implicito pelos sensores ao lado da catenaria ideal pelas pontas
  reais. Salva `localization_3d.png` na pasta do voo.
- Relatorio `docs/rover_tether_validation/main.tex`: secao
  `sec:x500-ball`, tabela de localizacao e figura 3D
  `fig:x500-ball-localization-3d` (`figures/x500_ball_localization_3d.png`,
  300 dpi, gerada por `plot_localization_3d`); enviado ao Overleaf
  (commits `3737f10` e `debc467`). Envio: `overleaf-sync -c
  docs/rover_tether_validation/overleaf.conf envia "<mensagem>"` (mensagem
  posicional, sem `-m`); push ao Overleaf so com pedido explicito do usuario.

Testes: `python3 -m pytest -q src/drone_sim/test` (com ROS e overlay
carregados) passa nos testes funcionais; `test_flake8` e `test_pep257`
falham porque varrem `build/` inteiro (pre-existente).

### Execucao manual (4 terminais)

Problema real encontrado: abas com `ROS_DOMAIN_ID=82` (valor do
benchmark) e outras com `1` (`~/.bashrc`) deixavam o drone so pairando.
Comandos atuais em `docs/TETHER_LOCALIZATION_HOVER.md`, secao
"Versao simplificada"; todos os terminais comecam com
`export ROS_DOMAIN_ID=1`.

### Pendencias sugeridas

1. Repetir a orbita de localizacao a 1,55 m (>= 3 voos; o benchmark com
   `--orbit-localization --altitude 1.55` faz sem GUI).
2. Medir os limites reais da fixacao da ancora no hardware (o usuario
   relata efeito de elevacao maior no fisico) e modela-los, em vez de
   `ball` livre ou +/-40 graus.
3. Verificar se `tether_post_joint` aplica seus limites
   (`No joint named [tether_post_joint]` no log).
4. Investigar o vies de cerca de -2 graus da elevacao na ancora.
5. Nos de telemetria manuais (`tether_telemetry`,
   `post_telemetry_collector`) leem `axis1/axis2` da `tip_joint`, sem
   significado com `ball`.
6. Commit seletivo das mudancas (nao usar `git add .`; ha resultados e
   PX4 nao rastreados na arvore).

## 2026-12-23 — Validation guide (report section 4)

- New `MATLAB/run_tether_shape_validation.m` runs the existing
  `plot_tether_shape_validation` on six cases (static, rover at rest/orbit
  sym+asym, X500 hover/orbit) using the `validation_geometry_20261223_*`
  captures. Output: `results/shape_validation/` (+ `shape_validation_summary.csv`).
- Ran `evaluate_tether_localization.py --phase localization_orbit` on
  `results/validation_geometry_20261223_x500/n30/capture`: catenary 3D RMS
  4.7 cm (max 10.6 cm), the second ball run at 1.55 m (manual one: 3.4 cm).
- Link shape: rover/static ≤1.3 mm RMS; X500 ≈1 cm RMS (peak 3 cm mid-cable).
  End-elevation error vs tangent 0.6–1.5° drops to 0.03–0.16° vs the chord
  of the first link (discretization). The X500 anchor −2° bias halves vs chord
  (2.34° → 1.11° RMS).
- Overleaf commit 0666bc4.
