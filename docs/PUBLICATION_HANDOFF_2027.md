# Handoff para publicacoes 2027

Snapshot tecnico: 2026-11-10, atualizado em 2026-11-11 apos a consolidacao
das worktrees.

Este documento organiza o que ja foi desenvolvido no projeto de drone cabeado
em tres linhas de publicacao candidatas: CROS 2027, ICUAS 2027 e um artigo de
periodico. Ele distingue resultados confirmados, prototipos, resultados
negativos e trabalho ainda necessario. Os nomes dos eventos sao alvos de
planejamento; escopo, datas e formato devem ser conferidos nas chamadas
oficiais antes da submissao.

## 1. Resumo executivo

O projeto ja possui quatro ativos tecnicos relevantes:

1. uma infraestrutura PX4 SITL + Gazebo Sim + ROS 2 para um X500 conectado a
   um tether discretizado;
2. um sensor geometrico de azimute/elevacao da tangente local do tether no
   frame do drone, com compensacao de atitude;
3. uma referencia fisica MuJoCo com voos de ate 70 elos e estudo do custo de
   contato progressivo com o solo;
4. uma infraestrutura MATLAB/Gazebo para comparar forma e tangentes do cabo
   discreto com uma catenaria analitica.

Ha material suficiente para estruturar tres manuscritos diferentes, mas ainda
nao ha tres artigos prontos. As principais lacunas sao repetibilidade
estatistica, consolidacao do codigo local em commits reproduziveis, validacao
dinamica independente do sensor e implementacao/calibracao do modelo nodal
reduzido proposto para Gazebo.

## 2. Estado do repositorio e branches

### `dev-shared`

```text
worktree: /home/lima/codes/ic/drone-cabo
HEAD:     e20522d87036b83b5efc451bed887aa7a5d9c450
```

Contem a arquitetura estrutural de 50 elos, o plugin angular, ferramentas de
validacao Gazebo/MATLAB e muitos resultados locais. A worktree esta suja e
possui codigo funcional nao rastreado. Nao executar `git clean`,
`git reset --hard` ou `git add .`.

Topologia principal:

```text
X500 base_link
  -> ball drone_cabo_joint
  -> raiz_cabo
  -> segment_1 ... segment_50, joints universal
  -> ponta_cabo
  -> fixed ponta_rover_joint
  -> rover_mecanum
```

### `shared`

```text
branch:   shared
HEAD:     bca45a038cc341c8260e7d35a50e35c454c2e148
acesso:   checkout pela worktree unica /home/lima/codes/ic/drone-cabo
```

Contem a historia mais completa da integracao PX4/Gazebo, conexao force-based,
instrumentacao, missoes OFFBOARD e o experimento MuJoCo versionado. A decisao
tecnica registrada e usar MuJoCo/N=70 como referencia offline e Gazebo/PX4
com um modelo reduzido para desenvolvimento operacional.

### `dev` local funcional

```text
branch:   dev
HEAD:     d459630
estado:   checkpoint local, dois commits a frente de origin/dev
acesso:   checkout pela worktree unica /home/lima/codes/ic/drone-cabo
```

Essa branch possui a execucao PX4/Gazebo mais recente validada. Usa 30 elos,
rover passivo, uma unica arvore DART e monitor direto de RTF via Gazebo
Transport 12. O ROS-Gazebo bridge local possui incompatibilidade de ABI e a
telemetria ROS dependente da bridge fica desabilitada por padrao.

Desde 2026-11-11 existe apenas uma worktree persistente:
`/home/lima/codes/ic/drone-cabo`. Nao misturar automaticamente as tres linhas;
trocar de branch somente depois de preservar ou guardar as alteracoes locais do
`dev-shared`.

## 3. Software e modelos existentes

### Geracao e dinamica do tether

- Gerador: `src/pacote_do_drone/models/build_tether.py`.
- Parametros: `src/pacote_do_drone/tether_package/parameters/tether_parameters.json`.
- SDF gerado: `src/pacote_do_drone/models/models_sim/cabo/model.sdf`.
- Modelo integrado: `src/pacote_do_drone/models/models_sim/x500_cabo/model.sdf`.
- Precisao de poses alterada para `.17g`.
- Frames dos links podem permanecer sem rotacoes acumuladas; a orientacao dos
  cilindros fica em visual, collision e inertial.
- Essas mudancas reduziram abortos DART associados a transforms quantizadas e
  perda de consistencia geometrica em cadeias longas.

O DART exige uma arvore de joints. Fixar estruturalmente as duas pontas de uma
cadeia que ja possui parent joints cria segunda parentalidade/closed kinematic
loop e e rejeitado. Esse resultado negativo foi reproduzido e documentado.

### Sensor angular do tether

Arquivos:

```text
src/pacote_do_drone/gz_plugins/TetherAngleSensor.cc
src/pacote_do_drone/gz_plugins/TetherGeometry.hh
src/pacote_do_drone/pacote_do_drone/sensores.py
docs/TETHER_FORCE_AND_ANGLE_MEASUREMENT.md
```

O sensor e observacional; nao existe link fisico dedicado. Ele usa as origens
dos primeiros segmentos junto ao drone, interpola sete pontos nos primeiros
`0.15 m` de comprimento de arco e ajusta uma tangente 3D. A tangente e
transformada do mundo ENU para o `base_link` FLU.

```text
t_hat_body = inverse(q_world_body) * t_hat_world
azimuth    = atan2(t_y, t_x)
elevation  = atan2(t_z, hypot(t_x, t_y))
```

Topicos principais:

```text
/cabo/drone/t_hat_world
/cabo/drone/t_hat_body
/cabo/drone/angles_body
/cabo/drone/angles_world
/cabo/drone/azimuth_body
/cabo/drone/elevation_body
/cabo/drone/sensor_status
```

### PX4/Gazebo e RTF

Ambiente validado:

```text
PX4            v1.14.4, commit 1555f2bd2229544c43966ab5f94879c41d8e1e01
Gazebo Sim     7.9.0, DART
ROS 2          Humble
airframe PX4   4001_gz_x500
```

No branch `dev`, o ciclo startup, arm, takeoff, hover, land e disarm passou
com o modelo de 30 elos:

```text
N                              30
comprimento                    2.4 m
massa dos segmentos            0.096 kg
massa aproximada do tether     0.121 kg
passo de fisica                0.004 s, 250 Hz
hover                          aproximadamente 1.64 m
roll/pitch no hover            -0.23 / -0.71 deg
RTF, ultimas 100 amostras      media 0.992
RTF, ciclo apos aquecimento    media 0.924, mediana 0.986
faixa observada                0.310 a 1.005
failsafe                       nao observado
```

A serie bruta dessa execucao esta apenas em `/tmp/drone_cabo_rtf.csv`; precisa
ser copiada para um diretorio de resultados com metadados antes de ser usada
em artigo.

### Referencia MuJoCo

Fonte versionada no branch `shared`:

```text
experiments/mujoco_px4/
docs/MUJOCO_TEST_REPORT.md
docs/SIMULATION_STRATEGY.md
```

Configuracao principal:

```text
MuJoCo                         3.14.0
fisica                         1000 Hz, strict lockstep
X500                           2.064307692 kg
tether                         2.5 m, 0.06 kg/m, 0.15 kg
joints                         ball
conexao terminal               constraint nativa connect
```

Resultados confirmados:

| Caso | Resultado | RTF / metrica principal |
| --- | --- | --- |
| X500 puro | PASS | RTF `1.000` |
| tether N=30 em voo | PASS | RTF `0.429`, erro de conexao max `0.50 mm` |
| tether N=70 estatico | PASS | RTF `0.0470` |
| tether N=100 estatico | PASS | RTF `0.0247` |
| voo vertical N=70 | PASS | RTF `0.0578`, roll/pitch max `1.50/0.60 deg` |
| deslocamento horizontal N=70 | PASS | RTF `0.0623`, deslocamento `0.433 m` para `0.5 m` |
| sweep de contato N=70 | PASS | RTF `0.102` a `0.038` |

No sweep completo, o numero medio de elos em contato passou de `0` a `63.8` e
a correlacao contatos/RTF foi `-0.879`. A cadeia N=70 foi estavel a 1000 Hz;
um teste a 500 Hz divergiu em `0.022 s`.

### Catenaria analitica e validacao estatica

Arquivos:

```text
MATLAB/gazebo_validation/
MATLAB/reference_original/
tools/analyze_static_catenary.py
results/tether_catenary_validation/
results/static_catenary/
results/static_tether_validation/
```

Comparacao drone-rover estabilizada:

```text
shape RMS / max               0.0963 / 0.1681 m
erro tangente terrestre       29.19 deg
erro tangente no drone        11.05 deg
slack geometrico              0.2243 m
```

Essa comparacao nao valida uma catenaria livre: a curva analitica atravessa o
solo (`z_min=-0.153 m`) e a cadeia Gazebo sofre influencia do piso e dos
limites das juntas.

No fixture force-based quase singular, os erros de forma foram `17.28 mm RMS`
e `21.84 mm max`, mas a forca saturou em `6 N` e nao houve equilibrio estatico.
O caso mecanico com dois terminais falhou corretamente por segunda
parentalidade no DART e por `L = distancia entre endpoints`, que corresponde
ao limite reto de tensao horizontal infinita, nao a uma catenaria finita.

## 4. Evidencias que podem ser citadas agora

| Evidencia | Status | Uso permitido |
| --- | --- | --- |
| Quadrantes N/S/E/W do sensor | Confirmado em banco geometrico | Validar convencoes e frames |
| Compensacao de atitude | Erro vetorial `1.21e-6 deg` em caso sintetico | Validar implementacao matematica |
| Sensor em voo com ground truth independente | Pendente | Nao afirmar validacao dinamica |
| PX4/Gazebo 30 elos, hover e RTF | PASS local, ainda sem commit/dataset arquivado | Resultado preliminar |
| MuJoCo N=30/70/100 | PASS e documentado | Referencia numerica e custo computacional |
| Contato progressivo MuJoCo | PASS | Analise de contatos versus RTF |
| Catenaria livre no caso drone-rover | Hipotese invalida | Resultado negativo/diagnostico |
| Dois terminais por joints no DART | FAIL reproduzivel | Limite topologico do backend |
| Modelo nodal reduzido Gazebo | Planejado, nao implementado | Trabalho futuro, nao resultado |

## 5. Publicacao candidata 1: CROS 2027

### Foco proposto

**Estimacao geometrica da orientacao local de um tether no frame de um UAV em
Gazebo Sim.**

Contribuicao central:

- estimador de tangente por janela fisica, independente da discretizacao;
- compensacao explicita da atitude do drone;
- convencoes ENU/FLU e tratamento da singularidade de azimute;
- infraestrutura reproduzivel de validacao cardinal e de catenaria.

### Material existente

- plugin `TetherAngleSensor` e monitor ROS 2;
- topicos de tangente e azimute/elevacao em world/body;
- casos N/S/E/W com quadrantes corretos;
- teste sintetico de atitude;
- comparacao de tangentes Gazebo/MATLAB;
- diagnostico claro para cabo tensionado versus frouxo.

### Experimentos minimos ainda necessarios

1. criar um ground truth independente da propria janela usada pelo sensor;
2. executar N/S/E/W dinamicos com o X500 estabilizado, ao menos 10 repeticoes;
3. testar roll, pitch e yaw separadamente e combinados;
4. fazer sweep da janela, por exemplo `0.05`, `0.10`, `0.15`, `0.20 m`;
5. comparar primeiro elo, regressao multiponto e referencia independente;
6. reportar erro angular medio, RMS, percentis, gaps/NaN e sensibilidade ao slack;
7. documentar custo computacional do plugin.

### Risco cientifico

Os erros praticamente nulos atuais sao de casos geometricos sinteticos e nao
demonstram robustez dinamica. O artigo deve evitar apresentar essa validacao
como evidencia experimental de um sensor fisico tipo joystick.

### Status

```text
codigo principal:             implementado
validacao estatica sintetica: PASS
validacao dinamica:           pendente
prontidao para submissao:     NAO
```

## 6. Publicacao candidata 2: ICUAS 2027

### Foco proposto

**Arquitetura de simulacao PX4 SITL/Gazebo para UAV cabeado com dinamica
multicorpos, instrumentacao e desempenho proximo de tempo real.**

Contribuicao central:

- integracao do X500/PX4 a um tether sem violar a arvore DART;
- inicializacao geometricamente coerente e geracao parametrica do cabo;
- ciclo completo arm/takeoff/hover/land;
- instrumentacao de RTF, atitude, conexao e orientacao do cabo;
- analise dos compromissos entre discretizacao, estabilidade e custo.

### Material existente

- launch PX4/Gazebo com descoberta portavel de caminhos;
- airframe upstream `4001`, sem patch PX4 obrigatorio;
- gerador de tether com alta precisao numerica;
- topologia valida drone-tether-rover em uma unica arvore;
- hover local estavel com 30 elos e RTF proximo de 1;
- historico de conexoes force-based, BallJoint e UniversalJoint;
- ferramentas OFFBOARD e gravacao temporal no branch `shared`.

### Experimentos minimos ainda necessarios

1. revisar os checkpoints locais `15ff963` e `d459630` antes de push/merge;
2. arquivar o CSV de RTF com commit, configuracao, hardware e versoes;
3. automatizar X500 puro e tethered com a mesma missao;
4. executar repeticoes de startup, hover, subida e deslocamento curto;
5. registrar erro de posicao, RPY, tensao, erro da conexao, saturacao e RTF;
6. comparar `N=10`, `20`, `30`, `40` mantendo massa/comprimento constantes;
7. separar custo do tether, contato com solo, GUI e telemetria;
8. resolver ou contornar a ABI do `ros_gz_bridge` para uma campanha integrada;
9. validar que a topologia rover-child representa o sistema fisico de interesse,
   ou substituir por uma constraint nao estrutural claramente documentada.

### Risco cientifico

O resultado RTF atual e uma unica execucao local e a massa/configuracao do
tether difere da referencia MuJoCo. Sem repeticoes e baseline X500 puro na
mesma maquina, ainda nao sustenta uma conclusao comparativa forte.

### Status

```text
integracao PX4/Gazebo:       funcional
voo basico:                  PASS local
RTF operacional:             PASS preliminar
campanha comparativa:        pendente
prontidao para submissao:    NAO
```

## 7. Publicacao candidata 3: periodico

### Foco proposto

**Modelagem multi-fidelidade e calibracao de tethers para UAVs: catenaria
analitica, MuJoCo de alta fidelidade e Gazebo/PX4 de tempo real.**

Contribuicao central:

- benchmark comum entre modelo analitico, cadeia multicorpos e modelo reduzido;
- estudo de convergencia com numero de elos e timestep;
- efeito do contato progressivo com o solo sobre RTF e tensao;
- identificacao das limitacoes topologicas/numericas do DART;
- modelo nodal Gazebo calibrado contra MuJoCo, preservando desempenho operacional;
- impacto da fidelidade do tether sobre controle e sensor angular.

### Material existente

- campanha MuJoCo N=30/70/100 e sweep de contato N=70;
- dados de voo vertical e horizontal;
- infraestrutura MATLAB de catenaria e tangentes;
- resultados negativos reproduziveis do DART;
- estrategia D0-D4 para um modelo nodal reduzido no Gazebo;
- baseline PX4/Gazebo operacional para receber o modelo reduzido.

### Trabalho indispensavel

1. implementar `ancora + 5 nos + extremidade passiva` sem joints estruturais;
2. validar isotropia, conservacao de comprimento, energia e ausencia de NaN;
3. calibrar massa, damping e restricoes contra casos MuJoCo sem contato;
4. executar convergencia `N=10/20/40` e sweep de timestep;
5. implementar contato nodal reduzido e repetir os patamares MuJoCo;
6. comparar forma, tensao, tangente, erro de conexao e RTF com intervalos de
   confianca;
7. integrar ao X500 e repetir hover/subida/deslocamento;
8. incluir analise de sensibilidade e incerteza dos parametros;
9. idealmente adicionar validacao experimental ou dados do sistema real.

Gates iniciais ja definidos no branch `shared`:

```text
erro de tensao media              <= 10%
erro da tangente no drone         <= 3 deg
erro maximo de comprimento        <= 1%
diferenca de isotropia lateral    <= 5%
erro de conexao RMS               <= 0.10 m
saturacao em Fmax                 < 1%
roll/pitch max em hover           <= 5 deg
RTF Gazebo alvo                   >= 0.5, preferencial >= 0.8
```

### Status

```text
referencia MuJoCo:             forte e reproduzivel
analise catenaria:             infraestrutura pronta, cenarios a corrigir
modelo nodal Gazebo:           nao implementado
validacao experimental:        ausente
prontidao para submissao:      NAO
```

## 8. Separacao entre os manuscritos

Para evitar fragmentacao artificial e sobreposicao indevida:

| Manuscrito | Pergunta principal | Resultado central exclusivo |
| --- | --- | --- |
| CROS | Como medir a direcao local do tether no frame do UAV? | Estimador, frames e validacao angular |
| ICUAS | Como executar PX4/Gazebo tethered com estabilidade e RTF operacional? | Arquitetura de sistema e campanha de voo |
| Periodico | Qual fidelidade de tether e necessaria e qual seu custo? | Benchmark multi-fidelidade e modelo reduzido calibrado |

O artigo de periodico deve citar e estender os artigos de conferencia, declarar
material reutilizado e acrescentar contribuicao substancial: modelo nodal,
calibracao cruzada, contato, convergencia e analise estatistica.

## 9. Prioridades para o proximo agente

### P0 - preservar e tornar reproduzivel

1. nao limpar a worktree unica enquanto o `dev-shared` estiver sujo;
2. inventariar diffs e arquivos nao rastreados do `dev-shared`;
3. revisar os checkpoints ja criados no branch `dev`;
4. nao versionar `px4/`, builds, ambientes, caches ou gigabytes de logs;
5. registrar URL/commit PX4 e hardware de cada campanha;
6. mover `/tmp/drone_cabo_rtf.csv` para um resultado versionavel ou manifesto.

### P1 - fechar o artigo do sensor

1. automatizar a campanha dinamica N/S/E/W;
2. definir ground truth independente;
3. executar sweep de janela e atitude;
4. produzir tabelas e plots com repeticoes.

### P2 - fechar o artigo de integracao

1. unificar runner PX4/Gazebo e gravador;
2. repetir X500 puro versus tethered na mesma maquina;
3. executar sweep de discretizacao e testes de voo curtos;
4. consolidar RTF, atitude, posicao e tensao.

### P3 - iniciar a contribuicao de periodico

1. implementar D1 do cabo nodal;
2. calibrar primeiro sem contato;
3. integrar ao X500 apenas apos os gates estaticos;
4. adicionar contato e repetir o benchmark MuJoCo.

## 10. Arquivos que o proximo agente deve ler primeiro

```text
docs/PUBLICATION_HANDOFF_2027.md
docs/AGENT_HANDOFF.md
docs/TETHER_FORCE_AND_ANGLE_MEASUREMENT.md
docs/MARSUPIAL_SYSTEM_IMPLEMENTATION_PLAN.md
docs/TEST_EXECUTION_GUIDE.md
shared:docs/MUJOCO_TEST_REPORT.md
shared:docs/SIMULATION_STRATEGY.md
dev:docs/LOCAL_RTF_VALIDATION.md
src/pacote_do_drone/models/build_tether.py
src/pacote_do_drone/gz_plugins/TetherAngleSensor.cc
src/pacote_do_drone/gz_plugins/TetherGeometry.hh
src/pacote_do_drone/launch/start_px4.launch.py
```

Para consultar arquivos de outro branch sem trocar esta worktree:

```bash
git show origin/shared:docs/MUJOCO_TEST_REPORT.md
git show origin/shared:docs/SIMULATION_STRATEGY.md
git show origin/dev:src/pacote_do_drone/launch/start_px4.launch.py
```

## 11. Instrucoes objetivas ao proximo agente

1. Trate os numeros deste documento como resultados com proveniencia, nao como
   uma unica baseline homogenea; as configuracoes Gazebo e MuJoCo diferem.
2. Nao declare validacao fisica a partir dos casos cardinais sinteticos.
3. Nao use a catenaria livre quando a curva atravessa o solo.
4. Nao tente fechar a cadeia DART com um segundo parent joint.
5. Nao ajuste ganhos do PX4 antes de separar geometria, dinamica e controle.
6. Use tempo simulado em missoes e analises de RTF.
7. Declare metricas e gates antes de executar cada campanha.
8. Preserve resultados negativos: eles justificam a arquitetura reduzida.
9. Antes de escrever abstracts, confirme os escopos e prazos oficiais dos
   veiculos de publicacao.
10. O primeiro entregavel recomendado e um checkpoint reproduzivel da worktree
    `dev`, seguido de uma campanha X500 puro versus tethered automatizada.
