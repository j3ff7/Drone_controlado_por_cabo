# Localização por cabo: X500 em hover

Ensaio em Gazebo/PX4 com 30 elos, 2,40 m de cabo, poste com colisão e
frames iniciais neutros. O drone decola, aproxima-se de um ponto com
heading fixo e mantém a pose até completar 15 s de coleta, após 4 s
de acomodação. O alvo fica a 1,49 m horizontalmente da âncora, com
`z = 1,47 m` para a origem do veículo. Esses valores são referências;
a análise usa as medições durante a janela real.

## Modelos e convenções

Referência: tese em `literature/`, seções 4.2.1 e 4.2.2, páginas
impressas 28–30. Comparamos a posição do **ponto de conexão no
drone** em relação à conexão na âncora, em eixos do Gazebo.
Não confundimos a posição do sensor com o centro do veículo.

Os sensores simulados apontam de cada extremidade para dentro do cabo
e publicam elevação positiva para baixo. Rotacionamos os vetores
locais para o mundo usando a orientação da montagem como entrada
conhecida. Neste teste essa atitude vem do simulador, não de um
estimador embarcado. A posição do Gazebo não entra nos estimadores;
é usada como referência de avaliação e para conduzir o hover.

- **Trigonométrico (4.1):** multiplica pelo comprimento `L` o versor
  do drone rotacionado para o mundo e invertido, pois a tangente do
  sensor aponta para a âncora no caso tenso.
- **Catenária (4.2–4.5, deslocamento de 4.6 e escala por comprimento
  de 4.7):** seja `m0` a inclinação no apoio e `m1` no drone, na
  direção horizontal âncora → drone. Assim, `m0 = az/hypot(ax,ay)`
  e `m1 = -dz/hypot(dx,dy)`, onde `a` e `d` são os versores
  medidos no mundo. Com `u = asinh(m)`:

```text
lambda = L / (m1 - m0)
distância horizontal = lambda * (u1 - u0)
desnível = lambda * (cosh(u1) - cosh(u0))
```

O azimute horizontal vem da âncora. A expressão de altura no código
é a forma racionalizada, equivalente. Essa implementação resolve
inconsistências de impressão da p. 30: tomando
`f1 = (u1-u0)/2` e `f2 = cosh(u1)-cosh(u0)`, o deslocamento horizontal
é `2*lambda*f1` e a escala é `L/sqrt(4*sinh(f1)^2 + f2^2)`, não a
expressão com `arcsinh` no denominador. As relações são verificadas
com catenárias ideais conhecidas, inclusive assimétricas. O método
não usa `T0`: emprega a alternativa baseada no comprimento e nos
dois ângulos. As forças permanecem registradas para diagnóstico.

São rejeitadas direções verticais sem azimute definido ou inclinações
incompatíveis com uma curva suspensa. O resumo inclui o número de
amostras válidas e o RMSE no subconjunto comum aos métodos. A diferença
de azimute das duas pontas é registrada porque uma catenária ideal
é planar; não se força a concordância entre os ângulos medidos.

## Executar

```bash
cd /home/lima/codes/ic/drone-cabo
source /opt/ros/humble/setup.bash
source install/drone-sim/local_setup.bash
OUT="results/localization_hover_$(date +%Y%m%d_%H%M%S)"
python3 src/drone_sim/scripts/x500_link_benchmark.py "$OUT" --links 30 --hover-localization
python3 src/drone_sim/scripts/evaluate_tether_localization.py "$OUT/n30/capture"
```

Use o workspace compilado conforme o [guia do X500](TESTE_ANGULOS_X500.md).
O gravador salva um limite inferior para a distância do cabo ao plano
z=0 usando todos os vértices e uma margem de 13,5 mm que cobre a geometria
dos elos e da esfera terminal. O critério de folga usa
`L - distância entre os terminais`. A ausência de contato com o chão
é avaliada no **hover**, não durante toda a decolagem e o pouso.
Contato com o poste e limites das juntas continuam possíveis, de modo
que o ensaio não equivale a uma catenária ideal na bancada.

No MATLAB, a partir da raiz do projeto:

```matlab
addpath("MATLAB");
plot_tether_localization_hover("results/x500_localization_hover/n30/capture", true);
```

## Resultado da captura de referência

O voo `results/x500_localization_hover` pousou e desarmou, sem
failsafe ou aborto do DART. Foram 749 amostras sincronizadas em
14,992 s, com RTF de 0,995 durante o hover. A média da posição global
da origem do veículo foi `(0,167, -0,013, 1,461) m`, com afastamento
da média de até 4,9 cm. A folga geométrica foi de pelo menos 24,3 cm
e o limite inferior da distância ao chão foi de 6,0 cm. O piloto
anterior, que chegou ao limite de estiramento antes da janela,
foi preservado separadamente em `results/x500_localization_pilot`.

| Método | RMSE X | RMSE Y | RMSE Z | RMSE 3D | Maior erro 3D |
|---|---:|---:|---:|---:|---:|
| Trigonométrico | 80,5 cm | 1,6 cm | 79,2 cm | 112,9 cm | 116,6 cm |
| Catenária | 6,9 cm | 1,2 cm | 19,4 cm | 20,7 cm | 27,2 cm |

A catenária reduziu o RMSE 3D em cerca de 82% neste hover. Seu maior
viés foi superestimar Z em 19,2 cm. O modelo trigonométrico foi
deliberadamente aplicado fora de sua hipótese de cabo esticado.
Como houve um único voo válido e não medimos contato com o poste nem
isolamos os limites das juntas, não atribuímos o viés residual a
uma causa específica.

## Órbita com altitude constante

Use a mesma extensão de 2,40 m e 30 elos. O novo cenário percorre
uma volta anti-horária com heading fixo, raio 1,49 m e altitude
comandada de 1,47 m, a 0,18 m/s. O círculo é centrado na posição
medida da âncora no início do ensaio; a posição da âncora em cada
amostra é usada para referenciar a localização. O gravador preserva
o progresso mesmo se a execução for interrompida.

```bash
OUT="results/localization_orbit_$(date +%Y%m%d_%H%M%S)"
python3 src/drone_sim/scripts/x500_link_benchmark.py "$OUT" --links 30 --orbit-localization
python3 src/drone_sim/scripts/evaluate_tether_localization.py "$OUT/n30/capture" \
  --phase localization_orbit
```

A avaliação separa três referências:

- Círculo comandado: comparação com o **frame do veículo** para
  quantificar erros radial, vertical e de trajetória no tempo.
- Separação real das pontas: comparação com os dois **estimadores de
  localização**, a partir das direções dos sensores e do comprimento.
- Catenária ideal dada a separação real: comparação dos **ângulos**
  medidos com tangentes teóricas calculadas independentemente.

O resumo registra também a folga e a distância conservadora do cabo
ao chão. Um limite inferior negativo não confirma contato, apenas
impede certificar folga nessa amostra. A comparação com teoria não
pressupõe que a dinâmica ou as restrições do poste sejam ideais.
Use `plot_tether_localization_orbit` no MATLAB para as figuras da órbita.

### Comparar com a órbita a 1,55 m

Para o teste gráfico, mantenha o procedimento de três terminais:
`start_post.launch.py tether_links:=30 neutral_frames:=true`, gravador em
um diretório novo com `segment_axes.json` copiado da pasta `Scenario:`,
e decolagem SITL com `MIS_TAKEOFF_ALT=1.85` após o aviso do script de voo.
No Terminal 2, com `OUT` apontando para a nova pasta do gravador, troque
apenas o comando do script de voo:

```bash
python3 -u src/drone_sim/scripts/fly_x500_localization_orbit.py \
  "$OUT/phases.json" --altitude 1.55
```

`--altitude` é o Z da órbita no Gazebo, não o parâmetro de decolagem do
PX4. Sem a opção, a referência permanece `1.47 m`. Mantenha a colisão
do poste ligada. Com raio de 1,49 m, a folga geométrica nominal cai de
27,3 para 21,5 cm. Os limites reais de 1,69 m de altitude e 2,38 m de
separação das pontas permanecem ativos. Compare nos dois voos a duração
dos patamares de azimute, a elevação no mundo, a força axial na âncora e
a menor folga medida. Uma redução do travamento não distingue por si
só contato com o poste de batente de junta.

Versão simplificada, um comando por terminal, depois dos mesmos
`source` em cada um. O gravador copia a calibração dos frames neutros do
cenário mais recente (`--runtime latest`) e só começa a gravar quando os
segmentos correspondem ao cabo em execução. Inicie os terminais em ordem.

Os quatro terminais precisam do mesmo `ROS_DOMAIN_ID`. Sem ele, o
script de voo não recebe as poses e o drone fica só pairando. O launch
mostra o domínio na linha `Scenario:` e o registra em
`build/px4-post-*/ros_domain_id`. O gravador e o script de voo encerram
com `ROS_DOMAIN_ID mismatch` se o domínio deles for diferente do da
simulação em execução. Enquanto espera o hover, o script de voo informa
a cada 10 s a condição que falta. Antes de cada comando, rode:

```bash
cd /home/lima/codes/ic/drone-cabo && source /opt/ros/humble/setup.bash && source install/drone-sim/local_setup.bash && export ROS_DOMAIN_ID=1
```

```bash
# T1: simulação (acrescente tip_joint_type:=universal para o modelo antigo)
ros2 launch drone_sim start_post.launch.py tether_links:=30 neutral_frames:=true
# T2: gravador, após "Ready for takeoff!"
python3 src/drone_sim/scripts/check_x500_tether_angles.py "results/localization_orbit_gui_$(date +%Y%m%d_%H%M%S)" --duration 150 --runtime latest
# T3: voo, usando a pasta mais recente do gravador
python3 -u src/drone_sim/scripts/fly_x500_localization_orbit.py "$(ls -td results/localization_orbit_gui_*/ | head -n 1)phases.json" --altitude 1.55
# T4: decolagem, após "Waiting for the operator to take off"
(cd "$(ls -td build/px4-post-*/ | head -n 1)" && B=/home/lima/codes/ic/drone-cabo/px4/PX4-Autopilot/build/px4_sitl_default/bin && "$B/px4-param" set MIS_TAKEOFF_ALT 1.85 && "$B/px4-commander" takeoff)
```

### Resultado da órbita a 1,55 m com `tip_joint` tipo `ball`

O voo manual `results/localization_orbit_gui_20261221_214704`, com o
padrão atual (`ball`, sem limites) e `--altitude 1.55`, completou
360,10° em 53,57 s simulados, pousou e desarmou. Com a junta `universal`,
todas as tentativas a 1,55 m abortaram; a comparação abaixo usa a
única órbita universal completa, a 1,47 m. Os voos diferem, portanto,
na altura e na junta. Nas 2.675 amostras, a folga mínima foi de 17,7 cm,
e o limite inferior de distância ao chão ficou positivo em todas
(mínimo de 7,9 cm). Os erros RMS radial e de altitude foram de 2,9 cm e
2,2 cm.

| Métrica (RMS) | Universal, 1,47 m | Ball, 1,55 m |
|---|---:|---:|
| Catenária, erro 3D | 1,171 m | 0,034 m (máx. 0,077 m) |
| Trigonométrico, erro 3D | 1,097 m | 1,034 m |
| Âncora vs. catenária ideal, azimute/elevação | 47,13° / 52,00° | 0,74° / 2,35° |
| Drone vs. catenária ideal, azimute/elevação | 6,19° / 2,30° | 1,13° / 0,38° |
| Amostras rejeitadas pela catenária | 11 | 0 |

Sem batentes, o ângulo da âncora segue a catenária ideal, e o
estimador por catenária localiza o drone com erro de poucos
centímetros. O trigonométrico continua perto de 1 m porque supõe cabo
esticado. Com a junta universal, o ângulo da âncora era determinado
pelos limites da junta terminal, não pelo cabo. É um único voo; repita
pelo menos três vezes antes de generalizar.

O [handoff do aborto DART](X500_ANCHOR_DART_HANDOFF.md) registra as
repetições instrumentadas, os batentes medidos e a comparação com o
curso terminal ampliado.

### Resultado da órbita

A primeira tentativa (`results/x500_localization_orbit`) abortou em
voo na asserção `isSymmetric` do solver DART. A segunda
(`results/x500_localization_orbit_repeat`), com a mesma física,
completou 360,03° em 53,38 s simulados, a RTF 0,996, e pousou e
desarmou sem failsafe. Nas 2.663 amostras da volta, a folga mínima
foi 23,3 cm e o limite inferior de distância ao chão, 3,1 cm.

O raio comandado de 1,49 m teve erro RMS de 2,8 cm. A altitude
medida variou de 1,384 a 1,531 m (média 1,472 m; erro RMS de 2,7 cm).
Comparando a posição real à referência com o mesmo tempo, o erro
RMS 3D do seguimento foi 22,5 cm; essa métrica inclui defasagem
ao longo da órbita e não é erro de localização.

| Método | RMSE 3D no conjunto comum (2.652 amostras) | RMSE vertical (amostras válidas) |
|---|---:|---:|
| Trigonométrico | 1,097 m | 0,772 m |
| Catenária | 1,171 m | 0,446 m |

Onze amostras não admitiram uma catenária com as inclinações
medidas. Contra a catenária ideal calculada a partir das pontas
reais, os erros RMS de azimute/elevação foram 47,13°/52,00° na
âncora e 6,19°/2,30° no drone. O sensor na âncora ainda concordou
com o eixo físico do elo (erro vetorial RMS de aproximadamente
0,00005°). A comparação não isola a contribuição das juntas
terminais, do contato no poste ou da dinâmica do cabo.

```matlab
addpath("MATLAB");
plot_tether_localization_orbit("results/x500_localization_orbit_repeat/n30/capture", true);
```
