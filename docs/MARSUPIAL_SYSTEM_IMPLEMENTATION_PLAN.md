# Plano de implementacao do sistema marsupial

## Baseline congelada

O branch `dev-shared` preserva a arquitetura funcional oriunda do `dev`. A
modelagem Gazebo permanece inalterada e e tratada como baseline validada.
Qualquer adaptacao necessaria para equivalencia com a solucao analitica e
feita no MATLAB ou no pos-processamento.

Nesta etapa nao sao alterados SDF, topologia, joints, massas, inercias,
geometria, colisoes, damping, forma inicial, endpoints, plugins ou passo de
fisica. Os hashes efetivos ficam em `configuration.json` de cada campanha.

## Etapa: validacao estatica da catenaria

Implementado:

1. Captura externa das joints `ponta_cabo`, `segment_50 ... segment_1` pelo
   topico `/world/<world>/pose/info`.
2. Ordenacao do endpoint terrestre para o drone.
3. Tangentes por ajuste PCA em janela configuravel de `0.15 m`.
4. Catenaria MATLAB ajustada aos endpoints reais, `L`, `rho` e gravidade da
   baseline.
5. Comparacao por comprimento de arco normalizado, com erros de forma,
   tangente, azimute e elevacao.
6. Verificacao por SHA-256 de que a baseline nao mudou durante o ensaio.

Resultado inicial de 2026-10-10:

- Gazebo/DART: estavel, sem aborto;
- cadeia em repouso: confirmada pela ausencia de deslocamento entre amostras;
- erro de forma: `0.0963 m RMS`, `0.1681 m max`;
- catenaria livre cruza o solo (`z_min=-0.153 m`);
- a solucao livre atravessaria o plano, e a cadeia discretizada tambem sofre
  influencia dos limites das juntas;
- conclusao: a hipotese de catenaria livre nao e valida para a pose inicial;
- tentativa de arm/takeoff aceita pelo PX4, seguida de failsafe e pouso antes
  de uma pose cardinal estavel.

## Proximos ensaios

1. Obter uma pose suportada pela baseline na qual toda a catenaria analitica
   fique acima do solo.
2. Repetir a comparacao sem alterar o modelo.
3. Posicionar o sistema fisicamente em N/S/E/W com o controlador/PX4 e gerar
   quatro capturas independentes.
4. Declarar PASS somente quando forma e tangentes forem comparadas sob
   hipoteses analiticas validas.

O teste cardinal geometrico existente valida sinais e quadrantes, mas nao
substitui a campanha dinamica de catenaria.

## Experimento isolado: dois endpoints fisicos

Em 2026-10-10 foi acrescentado um fixture sem drone e sem rover para o caso
`(0,0,0) -> (0,1.5,2.0) m`. O fixture inclui o mesmo `model://cabo`, fixa a
raiz ao mundo e aplica somente uma forca translacional com rampa na ponta. O
modelo fisico do tether permaneceu inalterado, comprovado pelos hashes salvos
em `results/static_catenary/final_diagnostic_20261010/configuration.json`.

Resultados:

- DART iniciou e encerrou sem erro;
- a curva MATLAB foi transladada corretamente para os endpoints fisicos;
- `T0=2 N` foi confirmado como componente horizontal `H`;
- MATLAB adaptado: `rho=0.04 kg/m`, `L=2.5032486 m`;
- Gazebo: `N=50`, `L=2.5 m`, joints `universal`;
- diferenca inevitavel de comprimento: `3.2486 mm`;
- movimento maximo observado: `2.791 mm`;
- endpoint superior a `10.392 mm` do alvo;
- forca do fixture saturada em `6 N`;
- erro de forma: `17.276 mm RMS`, `21.843 mm max`;
- erro de tangente: `6.128 deg` inferior, `1.431 deg` superior.

Status: `FAIL`. A infraestrutura de comparacao passou, mas o criterio de
equilibrio estatico nao. O caso solicitado e quase singular porque a distancia
entre endpoints e igual ao comprimento nominal do tether, enquanto a curva
analitica com `H=2 N` requer cabo mais longo. A proxima campanha deve alterar
somente o cenario analitico/posicao de teste ou estimar `H` para uma geometria
fisicamente compativel; nao deve alterar a dinamica validada do tether.

## Bloqueio: dois terminais mecanicamente fixos

O ensaio de 2026-10-11 substituiu a mola superior por `ball joints` ligando
fixtures estaticos aos dois terminais. O terminal inferior foi criado e ficou
exatamente em `(0,0,0)`. O DART recusou o terminal superior porque
`ponta_cabo` ja possui `joint_ponta` como parent interno. A ligacao com
`mast_tip` atribuiria um segundo parent e fecharia um loop cinematico.

O runner `tools/run_static_tether_validation.sh` agora executa esse preflight e
falha antes da coleta. Resultado autoritativo:

```text
results/static_tether_validation/mechanical_required_20261011_r2
anchor_joint_error = 0 m
upper_terminal_error = 3.283291 m
second_parent_error = true
collection_authorized = false
```

A geometria exigida tambem tem `L-distance=0`. Assim, mesmo uma constraint
pontual externa levaria ao limite reto e singular `T0 -> infinito`, nao a uma
catenaria finita identificavel.

Status da etapa: `FAIL`, bloqueada por topologia e geometria. Proximos passos
necessarios, sujeitos a instrucao:

1. escolher `||p_upper-p_anchor|| < 2.5 m`, preservando o tether;
2. implementar uma constraint pontual nao estrutural no backend DART, ou usar
   arquitetura que nao atribua um segundo parent ao link terminal;
3. somente depois habilitar captura de joints, fitting de `T0` e comparacao.
