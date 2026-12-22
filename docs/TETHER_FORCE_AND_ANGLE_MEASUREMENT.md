# Medicao de orientacao do tether

## Conexao atual

- Metodo: junta estrutural `ball` chamada `drone_cabo_joint`.
- Link/frame do drone: `x500_cabo::base_link`.
- Ponta do cabo junto ao drone: `raiz_cabo`, seguida de `segment_1`.
- Ponta oposta: `segment_50`, `ponta_cabo` e junta fixa ao `rover::base_link`.
- O leitor legado procurava juntas inexistentes (`cabo_dinamico::joint_1_x/y`)
  e nao media a tangente da Figura 4.1.

O cabo e incorporado ao modelo `x500_cabo` em `z=0.2 m`. A junta `ball`
permite orientacao relativa livre, mas o sensor descrito aqui nao usa posicao
de junta nem direcao de forca.

## Sensor geometrico

O plugin `TetherAngleSensor` usa as origens, no mundo, de `segment_1` ate
`segment_50`, ordenadas do drone para o rover. Nos primeiros `0.15 m` de
comprimento de arco ele interpola sete pontos igualmente espacados e ajusta
uma reta 3D por minimos quadrados. Como os segmentos sao ordenados do drone
para o rover, o resultado do ajuste e invertido: `t_hat_world` aponta do cabo
para o attachment no drone. Essa e a orientacao ancora->drone usada para
`alpha_d` e `beta_d` na condicao tensa.

Para segmentos nominais de `0.05 m`, a janela cobre aproximadamente os tres
primeiros segmentos junto ao drone. A janela fisica evita que a estimativa
dependa de um numero fixo de elos e reduz ruido local.

O frame global do Gazebo e ENU: `+x` leste, `+y` norte e `+z` para cima. O
`base_link` do X500 usa FLU: `+x` frente, `+y` esquerda e `+z` para cima.
A compensacao de atitude e:

```text
t_hat_body = R_BW * t_hat_world = inverse(q_WB) * t_hat_world
```

Os angulos, em graus, sao:

```text
azimuth   = atan2(t_y, t_x)
elevation = atan2(t_z, sqrt(t_x^2 + t_y^2))
```

Assim, azimute zero aponta para a frente do drone, `+90 deg` para a esquerda,
e elevacao positiva aponta para cima. Um cabo descendo verticalmente a partir
do drone mede `+90 deg`, pois a tangente e orientada do cabo para o drone.
Perto da vertical, compare vetores por produto
escalar, pois o azimute fica mal condicionado.

## Topicos ROS 2

O plugin publica diretamente em ROS 2 e tambem em Gazebo Transport:

| Topico | Tipo ROS 2 | Conteudo |
|---|---|---|
| `/cabo/drone/t_hat_world` | `geometry_msgs/Vector3` | tangente unitaria no mundo |
| `/cabo/drone/t_hat_body` | `geometry_msgs/Vector3` | tangente unitaria no drone |
| `/cabo/drone/angles_body` | `geometry_msgs/Vector3` | `x=az`, `y=el`, graus |
| `/cabo/drone/angles_world` | `geometry_msgs/Vector3` | `x=az`, `y=el`, graus |
| `/cabo/drone/azimuth_body` | `std_msgs/Float64` | azimute no drone, graus |
| `/cabo/drone/elevation_body` | `std_msgs/Float64` | elevacao no drone, graus |
| `/cabo/drone/azimuth_world` | `std_msgs/Float64` | azimute global, graus |
| `/cabo/drone/elevation_world` | `std_msgs/Float64` | elevacao global, graus |
| `/cabo/drone/rpy` | `geometry_msgs/Vector3` | atitude do `base_link`, graus |
| `/cabo/drone/sensor_status` | `geometry_msgs/Vector3` | janela, pontos e validade |

`sensor_status.z=1` indica medida valida. O sensor e somente observacional e
nao aplica forcas ou momentos.

## Validacao cardinal

A campanha em `results/tether_angle_cardinal_20261009` usa uma ancora em
`(0,0,0)`, distancia horizontal de `1 m`, altitude de `1 m` e cabo reto/tenso.
O ground truth e calculado independentemente pelo vetor unitario da ancora
para o drone. Resultados:

| Caso | Posicao | Az esperado/medido | El esperado/medido | Erro vetorial |
|---|---|---:|---:|---:|
| N | `(0,1,1)` | `90/90 deg` | `45/45 deg` | `0 deg` |
| S | `(0,-1,1)` | `-90/-90 deg` | `45/45 deg` | `0 deg` |
| E | `(1,0,1)` | `0/0 deg` | `45/45 deg` | `0 deg` |
| W | `(-1,0,1)` | `180/180 deg` | `45/45 deg` | `0 deg` |

Com a direcao global mantida e atitude `(10,-15,30) deg`, o erro vetorial no
frame do drone foi `1.21e-6 deg`, confirmando a compensacao de atitude.

Para tether frouxo, a linha ancora-drone nao e ground truth da elevacao local.
Nesse regime, a referencia deve vir de pontos locais independentes, fotografia
3D ou outro estimador que nao reutilize a saida deste plugin.

## Limitacoes atuais

O ensaio cardinal e um banco geometrico estatico, nao uma campanha de voo
PX4. No modelo dinamico atual a ponta oposta esta fixa a um rover dinamico em
`(2.5,0,0)`, nao a uma ancora estatica na origem. Essa topologia deve ser
considerada ao interpretar medidas durante voo.

## Validacao estatica Gazebo x MATLAB

> A modelagem Gazebo permanece inalterada e e tratada como baseline validada.
> Qualquer adaptacao necessaria para equivalencia com a solucao analitica e
> feita no MATLAB ou no pos-processamento.

A baseline efetiva de 2026-10-10 e o branch `dev-shared`, commit-base
`e20522d87036b83b5efc451bed887aa7a5d9c450`, complementado pelos hashes
registrados em cada `configuration.json`, pois havia alteracoes funcionais
locais ainda sem commit. A configuracao observada e:

| Grandeza | Valor |
|---|---:|
| Comprimento `L` | `2.5 m` |
| Segmentos | `50` |
| Comprimento por segmento | `0.05 m` |
| Densidade linear | `0.04 kg/m` |
| Massa por segmento | `0.002 kg` |
| Massa dos 50 segmentos | `0.100 kg` |
| Massa extra raiz/ponta | `0.020/0.005 kg` |
| Juntas da cadeia | `universal`, dois eixos, `+-30 deg` |
| Conexao no drone | `base_link <ball> raiz_cabo` |
| Endpoint terrestre | `ponta_cabo <fixed> rover::base_link` |
| Gravidade do world PX4 | `9.8 m/s^2` |
| Passo de fisica | `0.004 s` |
| Colisoes | habilitadas, `self_collide=false` |

As origens dos links representam as joints: `segment_1` fica junto ao drone,
`segment_50` precede a ponta e `ponta_cabo` e o endpoint no rover. Para a
analise, a ordem e invertida para `ponta_cabo -> segment_50 -> ... ->
segment_1`, sempre apontando do endpoint terrestre para o drone.

O MATLAB usa a catenaria livre, flexivel, inextensivel e de peso uniforme. O
parametro da referencia e:

```text
lambda = H / (rho*g)
```

onde `H` e a componente horizontal da tensao. Como o world atual nao publica
os sensores `/cabo/tensao_*`, `lambda` e `H` sao inferidos de `L` e dos
endpoints medidos. Forca nao e usada para estimar a tangente.

Na captura estabilizada `results/tether_catenary_validation/
baseline_settled_20261010`, a cadeia tinha endpoints `(2.266,0,0.413) m` no
rover e `(0,0,0.200) m` no drone. Os resultados foram:

| Metrica | Resultado |
|---|---:|
| Erro RMS de forma | `0.0963 m` |
| Erro maximo de forma | `0.1681 m` |
| Erro da tangente no endpoint terrestre | `29.19 deg` |
| Erro da tangente no drone | `11.05 deg` |
| `H` analitico inferido | `0.5835 N` |
| Slack geometrico | `0.2243 m` |

A catenaria livre chega a `z=-0.153 m`, enquanto a cadeia discretizada fica
proxima do plano (`z` minimo das joints `0.0145 m`). Portanto, a catenaria
livre nao e geometricamente admissivel nesse world sem atravessar o solo. A
forma do Gazebo tambem e influenciada pela discretizacao e pelos limites das
juntas; a captura, isoladamente, nao prova quais segmentos estao em contato.
Os resultados nao justificam alterar o Gazebo.

As tangentes de ambas as curvas sao estimadas com PCA sobre a mesma janela
fisica de `0.15 m`. As derivadas exatas da catenaria tambem ficam registradas
em `angles.json`.

O teste cardinal geometrico anterior continua valido para quadrantes. A nova
campanha cardinal de catenaria dinamica permanece pendente: a baseline usa um
rover movel como endpoint terrestre e nao oferece quatro poses estaticas
equivalentes sem comandar fisicamente drone/rover. Nao foram teleportados
links nem modificada a topologia apenas para produzir esses casos.

Foi tentado arm/takeoff via MAVLink para obter uma pose suspensa. O PX4 aceitou
os comandos e detectou takeoff, mas ativou failsafe e pousou antes de atingir
uma configuracao cardinal estavel. Por isso nao foram fabricados resultados
N/S/E/W a partir de amostras transitorias.

### Caso isolado entre dois pontos fisicos

O fixture em `scenarios/static_catenary` remove drone, rover e contato com o
solo. Ele reutiliza `model://cabo` sem modificacoes, fixa `raiz_cabo` ao mundo
em `(0,0,0)` e conduz `ponta_cabo` para `(0,1.5,2.0)` com uma forca
translacional spring-damper. Essa forca nao restringe orientacao e nao aplica
torque. Os frames inferior e superior sao alinhados ao frame world.

Na referencia MATLAB, `T0=2 N` e a componente horizontal constante `H` da
tensao, e nao a magnitude total da tensao em uma extremidade. A densidade foi
adaptada de `0.0604 kg/m` para os `0.04 kg/m` do Gazebo. A curva original foi
transladada por `(0,-2.9361,-1.35956) m`; a origem virtual MATLAB nao foi
modelada como uma segunda ancora.

Com esses parametros, a curva analitica possui `L=2.5032486 m`. O tether do
Gazebo possui `L=2.5 m`, exatamente igual a distancia retilinea entre os dois
alvos. Existe, portanto, uma incompatibilidade de comprimento de `3.2486 mm`.

Resultado de `results/static_catenary/final_diagnostic_20261010`:

| Metrica | Resultado |
|---|---:|
| Movimento maximo da cadeia na janela | `2.791 mm` |
| Movimento RMS | `0.789 mm` |
| Erro do endpoint superior | `10.392 mm` |
| Forca do fixture | `6.0 N`, saturada |
| Erro RMS de forma | `17.276 mm` |
| Erro maximo de forma | `21.843 mm` |
| Erro angular da tangente inferior | `6.128 deg` |
| Erro angular da tangente superior | `1.431 deg` |
| MATLAB inferior, az/el | `90.000/47.664 deg` |
| Gazebo inferior, az/el | `82.924/51.748 deg` |
| MATLAB superior, az/el | `90.000/57.804 deg` |
| Gazebo superior, az/el | `90.524/59.209 deg` |

As tangentes Gazebo sao calculadas geometricamente por PCA sobre uma janela de
`0.15 m`, usando `segment_1...4` na ancora e
`segment_48...50,ponta_cabo` no ponto superior. O sentido e sempre da ancora
inferior para o endpoint superior. A comparacao de forma usa comprimento de
arco normalizado e a geometria media de 40 amostras a cada `0.5 s`.

O DART nao abortou, mas a cadeia permaneceu oscilatoria e a forca do fixture
ficou saturada. Logo, `6 N` nao pode ser tratado como uma tensao Gazebo
equivalente a `T0`: durante movimento, a forca tambem acelera a extremidade e
`T0` designa apenas a componente horizontal da solucao analitica. O caso e
classificado como `FAIL` pelo requisito de equilibrio estatico. O modelo do
tether nao deve ser ajustado para forcar concordancia com esta geometria quase
singular.

### Verificacao da fixacao mecanica nas duas extremidades

Em 2026-10-11 foi testada a topologia explicitamente mecanica:

```text
anchor_link estatico -> ball -> raiz_cabo -> cadeia -> ponta_cabo
mast_tip estatico    -> ball -> ponta_cabo
```

O primeiro terminal passou: `anchor_link`, `raiz_cabo` e `joint_1` ficaram em
`(0,0,0)`. O segundo terminal nao pode ser criado como joint estrutural pelo
DART. A mensagem reproduzivel foi:

```text
Asked to create a joint between links [mast_tip] as parent and [ponta_cabo]
as child, but the child link already has a parent joint of type
[UniversalJoint].
```

Esse erro nao e um problema de offset ou de fitting. `ponta_cabo` ja e child
de `joint_ponta`, a ultima junta interna validada. Adicionar
`mast_tip -> ponta_cabo` fornece um segundo parent e fecha um loop cinematico
entre dois corpos estaticos. Inverter a junta faz o SDF carregar, mas cria um
braco rigido entre a ponta e o mastro, pois o frame da junta e calculado a
partir da configuracao inicial; a origem de `ponta_cabo` nao fica no alvo.

Ha ainda uma incompatibilidade matematica independente da topologia:

```text
L = 2.5 m
||p_upper - p_anchor|| = sqrt(1.5^2 + 2.0^2) = 2.5 m
slack = 0
```

Uma catenaria com peso e curvatura possui comprimento estritamente maior que
a corda entre os endpoints. Para esses valores, a solucao limite e uma reta
com `T0 -> infinito`; portanto nao existe `T0*` finito para identificar. O
ajuste e a coleta de forma foram corretamente bloqueados antes de produzir
resultados sem validade fisica.

A verificacao automatica usa tolerancia de `1e-5 m` e esta em
`tools/check_static_tether_fixture.py`. A evidencia autoritativa esta em
`results/static_tether_validation/mechanical_required_20261011_r2`:

| Verificacao | Resultado |
|---|---:|
| `anchor_joint_error` | `0 m` |
| `upper_terminal_error` | `3.283291 m` |
| `anchor_joint_drift` | `0 m` |
| segunda parentalidade rejeitada | `true` |
| geometria de catenaria finita | `false` |
| coleta autorizada | `false` |

Para prosseguir sem alterar a cadeia validada sao necessarias duas mudancas de
cenario: uma constraint pontual nao estrutural suportada pelo backend para o
terminal superior e uma distancia entre endpoints estritamente menor que
`2.5 m`. Uma spring-damper nao satisfaz a nova exigencia de fixacao mecanica
exata.
