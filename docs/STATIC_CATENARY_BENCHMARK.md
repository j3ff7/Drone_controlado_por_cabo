# Catenária estática: precisão e RTF por discretização

Ensaio com Gazebo Garden (DART), sem rover, drone, vento ou interface gráfica
durante a medição. A cadeia começa em `(0,0,1.10)` e termina perto de
`(2,0,1.75)` m. O comprimento é 2,40 m, a densidade linear é 0,04 kg/m
e a massa dos elos é 0,096 kg em todos os casos. O solo mantém colisão;
os postes são apenas visuais.

O primeiro apoio é fixo, com junta esférica na entrada do cabo. O apoio
superior aplica uma força spring-damper no terminal, sem torque corretivo:
240 N/m, 1 N·s/m e limite de 8 N. Isso evita criar uma segunda junta-pai no
DART. Não é uma fixação rígida: a referência analítica usa os pontos
medidos e o relatório quantifica o deslocamento em relação ao alvo.

No piloto, o gerador original abortou em
`Joint::setTransformFromParentBodyNode` com 60 e 90 elos. Apenas no
fixture de bancada, as rotações iniciais são incorporadas à geometria,
às inércias e aos eixos das juntas. Os frames dos elos começam alinhados.
Essa transformação também é aplicada à comparação de 30 elos. A baseline
de voo e a do rover não mudam.

## Reproduzir

```bash
cd /home/lima/codes/ic/drone-cabo
cmake -S src/drone_sim/experiments/static_catenary -B build/catenary_benchmark -DCMAKE_BUILD_TYPE=Release
cmake --build build/catenary_benchmark -j 4
ulimit -c 0
PYTHONPATH="$PWD/src/drone_sim" python3 src/drone_sim/scripts/static_catenary_benchmark.py \
  "results/static_catenary_link_sweep_$(date +%Y%m%d_%H%M%S)" \
  --links 30 60 90 --duration 40 --repeats 3
```

Use a mesma máquina e feche outras simulações para comparar RTF. O passo
de física é 1 ms, com pacing desligado. RTF é segundos simulados por
segundo de relógio, calculado nos últimos 5 s de cada execução. O custo do
Gazebo, transdutores e gravação faz parte dessa medição. O RTF do rover e
do X500 precisa ser medido separadamente.

O relatório grava o SDF, parâmetros, `samples.csv`, os dois wrenches
brutos, `equilibrium.csv`, `profile.csv` e `summary.json`. O perfil é
comparado nos pontos de mesmo comprimento de arco, não nos mesmos x.
As direções usam a mesma medição geométrica do sensor virtual, entre
duas origens terminais consecutivas, no frame dos apoios alinhado ao
mundo. A referência ideal usa a tangente infinitesimal: parte do erro
vem dessa diferença de janela. O resumo também inclui a secante ideal
de um elo para separar esse efeito. Azimute é positivo de +X para +Y
e a elevação é positiva para baixo. A bancada reutiliza a função
geométrica do sensor; não testa novamente o transporte ROS 2.

As duas forças vêm dos sensores das juntas junto ao cabo e são
convertidas ao frame global. Com a polaridade referente à força do
apoio sobre o cabo, o resíduo é a soma das forças nas duas pontas mais
o peso distribuído (0,94176 N). Os terminais de 20 g e 5 g ficam fora
desse corpo livre; a força externa no terminal superior é registrada
separadamente e inclui seu próprio peso.

## Resultados (40 s simulados, três execuções por resolução)

Gazebo 7.9.0 em Intel i7-12700H. RTF é a mediana e o intervalo das
execuções; a configuração de 30 elos tem 31 juntas do cabo, incluindo
as terminais, mais uma junta fixa ao mundo. A mesma contagem vale para
as outras malhas (`N + 1` juntas do cabo, mais a fixa). O gerador mantém
seu piso de inércia numérico; não se trata de uma comparação de
convergência transiente com inércias contínuas exatas.

| Elos | Massa/elo (g) | RTF mediano (mín.–máx.) | Forma média RMS (mm) | Erro de elevação inferior/superior (°) | Movimento residual máximo (mm) |
|---:|---:|---:|---:|---:|---:|
| 30 | 3,200 | 8,43 (6,06–8,49) | 0,195 | −1,44 / −0,64 | 1,23 |
| 60 | 1,600 | 3,09 (2,28–3,51) | 0,068 | −0,73 / −0,31 | 4,18 |
| 90 | 1,067 | 1,29 (1,26–1,88) | 0,115 | −0,46 / −0,23 | 6,79 |

Os azimutes coincidiram com 0° e ±180°, como esperado para esta
geometria planar. Comparadas à **secante** ideal de um elo, as
elevações diferiram no máximo 0,027°. As trações ideais foram
0,51045 N (inferior) e 0,76438 N (superior); o erro absoluto da média
ficou abaixo de 0,0003 N em todas as resoluções. O resíduo RMS do
balanço foi 2,1 / 7,8 / 12,0 mN, respectivamente.

O cabo ficou a pelo menos 0,84 m do solo nas amostras registradas.
O apoio superior ficou a 3,36 mm do alvo; não houve saturação na
janela de análise. O erro de forma é do perfil **médio**: o máximo
RMS instantâneo na janela foi 0,87 / 2,90 / 4,72 mm. A 90 elos,
não se deve interpretar o erro médio menor que um milímetro como
ausência de oscilação.

Uma execução complementar de 100 s para cada uma das malhas finas,
em `results/static_catenary_link_sweep_long`, reduziu o movimento
residual para 0,52 mm (60) e 1,57 mm (90). O erro RMS da forma média
foi 0,051 mm e 0,021 mm, respectivamente. Isso distingue o
assentamento mais lento do erro de discretização do perfil.

## MATLAB

```matlab
cd('/home/lima/codes/ic/drone-cabo')
addpath("MATLAB")
plot_static_catenary_benchmark("results/static_catenary_link_sweep", true)
```

O script mostra forma, erro angular, erro de tração e RTF, e exporta
`static_catenary_benchmark.png` na pasta da campanha.
