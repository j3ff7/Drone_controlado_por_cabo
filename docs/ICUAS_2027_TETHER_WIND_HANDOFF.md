# Handoff para ChatGPT: Tethered Systems, ICUAS 2027

## Papel e primeira tarefa

Atue como colaborador de pesquisa e escrita científica. Ajude a delimitar
um artigo em inglês para o ICUAS 2027 sobre o efeito do modelo de arrasto
do cabo na localização de um UAV cabeado. Comece propondo a pergunta de
pesquisa, a contribuição frente aos trabalhos relacionados, uma matriz
mínima de experimentos e um esqueleto do artigo. Não invente resultados,
nem escreva o resumo como se o estudo comparativo já estivesse concluído.
Este chat não deve presumir acesso ao repositório, ao Notion ou aos CSVs;
solicite os arquivos ou use os números reproduzidos abaixo.

## Recorte da publicação

- **Título de trabalho:** *When Does Tether Drag Matter for UAV Localization?
  A Comparative Study of Wind-Load Models.*
- **Alternativa sem resultados de localização:** *From Uniform Wind Loads
  to Segmentwise Drag: Effects on Tether Shape, End Angles, and Tension.*
- **Pergunta:** em quais combinações de vento, inclinação e folga do cabo
  o modelo simplificado produz um erro de localização relevante?
- **Hipótese:** a orientação variável dos segmentos muda a distribuição
  do arrasto. Isso pode mudar os ângulos terminais e induzir erro num
  estimador de posição por catenária, mas a magnitude e até a relevância
  desse efeito ainda precisam ser medidas.
- **Contribuição pretendida:** delimitar quando uma aproximação simples
  basta e quando o modelo por elo faz diferença. A lei de arrasto em si
  não é a novidade. Um resultado de baixa sensibilidade também é útil.

## O que existe e foi medido

O projeto usa Gazebo Garden/DART, ROS 2 Humble e MATLAB. Há sensores
virtuais reutilizáveis de azimute e elevação nos frames locais e sensores
de força/momento nas juntas terminais da bancada. Os ensaios de referência
sem vento incluíram cabo livre, massa suspensa e queda a partir de 90°.
Esses ensaios verificam a instrumentação virtual; não validam a precisão
de sensores físicos nem um modelo aerodinâmico.

**Bancada do ensaio com vento:** cabo de 2,56 m, 32 elos de 0,08 m,
102,4 g no total; esfera livre de 100 g. O vento de 4 m/s em +X foi ligado
a 6,013 s e desligado a 36,014 s, em um ensaio de 110 s simulados.
Apenas o cabo recebeu força direta do vento, não a esfera.

| Média nos últimos 5 s de cada fase | Sem vento | Com vento | Recuperação |
| --- | ---: | ---: | ---: |
| Deslocamento lateral da esfera (m) | 0,000 | 0,321 | 0,012 |
| Elevação no topo (°) | 90,00 | 78,43 | 89,76 |
| Tração axial no topo (N) | 1,9849 | 2,0267 | 1,9850 |
| Tração axial junto à esfera (N) | 0,9807 | 0,9806 | 0,9810 |

A reação horizontal no topo durante o vento foi de **0,40962 N**,
coerente com os **0,40960 N** previstos pela lei nativa
`F_i = m_i k (v_vento - v_i)`. Essa é uma verificação de consistência,
não uma confirmação da carga sobre um cabo real. O WindEffects não usa
diretamente o diâmetro ou a orientação local do elo. Ainda houve pico
residual de 0,074 m nos últimos cinco segundos, portanto não se deve
descrever o fim do ensaio como repouso completo.

## Experimento mínimo proposto para o artigo

1. **Três modelos:** referência sem vento; WindEffects; arrasto transversal
   quadrático por segmento. Para o terceiro, usar diâmetro físico,
   comprimento e a componente da velocidade relativa normal ao eixo local.
   Obter o coeficiente de uma referência compatível com a faixa de Reynolds,
   definir a área de referência e não aplicar dois modelos aos mesmos elos.
2. **Verificar a implementação:** um segmento a 0°, 45° e 90° em relação
   ao fluxo, e cabo reto com 32 e 64 elos, preservando comprimento e
   diâmetro. Distinguir essa verificação numérica de validação física.
3. **Comparar sem misturar efeitos:** a 4 m/s, fazer uma comparação com
   a mesma carga total no caso reto e transversal, depois manter os
   parâmetros fixos para os casos inclinado e com folga. Essa normalização
   serve para isolar o efeito da distribuição da carga; não substitui
   uma comparação com coeficientes físicos independentes. Expandir para
   outras velocidades e direções só após verificar esses casos.
4. **Medir o efeito no estimador:** aplicar o mesmo estimador por catenária
   aos três modelos. Usar os ângulos terminais e o comprimento do cabo
   como entradas de um estimador já definido, ou usar força como entrada
   apenas se o método escolhido a exigir. Comparar a posição estimada à
   pose de referência do Gazebo, sem entregar essa pose ao estimador.
   Informar erro 3D, componentes horizontal e vertical, ângulos terminais
   e forças. Tratar azimute próximo da vertical como mal condicionado.
5. **Organizar os resultados:** começar em regime quase estático e sem
   contato com o solo; analisar transientes separadamente. Figura
   principal sugerida: mapa do erro de localização por intensidade do
   vento e geometria, com um limiar justificado pela aplicação. A bancada
   suspensa verifica a resposta mecânica; para a alegação de localização,
   acrescentar cenários com variedade de poses dos terminais.

## Ensaio físico opcional

Usar a mesma ideia de cabo pendurado, sem voo. Registrar vento natural
(velocidade e direção), reação horizontal no topo e posição da esfera
por vídeo calibrado, com relógios sincronizados. Um anemômetro permite
um piloto; dois a alturas diferentes ajudam a avaliar a variação do
vento ao longo do cabo. Começar por janelas quase estacionárias,
reproduzir os registros nos modelos e considerar separadamente o arrasto
da esfera e a influência do mastro. Se houver ajuste, reservar registros
independentes para avaliação. A bancada pode validar força e deflexão;
validar localização exige posição de referência do alvo no ensaio físico.

## Trabalhos relacionados e fontes

- [Beffert e Zell, *Low-Latency Quasi-Static Modeling of UAV Tether Aerodynamics*, ICUAS 2026](https://arxiv.org/abs/2512.22588v3): antecedente mais próximo; compara arrasto uniforme e modelo discretizado, com medições de tração em voo. Diferenciar nosso trabalho pelo impacto nos ângulos e no erro de localização.
- [Borgese et al., *Tether-Based Localization for Cooperative Ground and Aerial Vehicles*, IEEE RA-L, 2022](https://doi.org/10.1109/LRA.2022.3187504): localização por catenária com ângulos das extremidades; vento e oscilações são fontes de erro.
- [*Analysis of Wind Field Response Characteristics of Tethered Balloon Systems*, Aerospace, 2024](https://www.mdpi.com/2226-4310/11/5/360): exemplo de carga aerodinâmica por segmento. Não importar os coeficientes sem avaliar a faixa de aplicação.
- [Código do WindEffects no Gazebo Garden](https://github.com/gazebosim/gz-sim/blob/gz-sim7/src/systems/wind_effects/WindEffects.cc#L529-L572): referência da aproximação nativa.
- [ICUAS 2027](https://www.uasconferences.com/): verificar datas e regras na página oficial antes de fechar o plano de submissão.

## Artefatos e estado

- Notion: [Pesquisa / myPapers / Tethered-Systems - ICUAS 2027](https://app.notion.com/p/4387a11526fd819ab87bf7c5b6ae984c?pvs=204).
- Repositório local: `/home/lima/codes/ic/drone-cabo`, branch `dev-rogerio`.
- Reprodução e números da bancada: `docs/TETHER_WIND_TEST.md`,
  `src/drone_sim/scripts/hanging_tether_wind.py` e
  `MATLAB/plot_tether_wind.m`.
- Dados locais: `build/tether-tension/wind_cable_only/`, especialmente
  `summary.json`, `wind_response.png`, `upper_angles.csv`,
  `upper_wrench.csv`, `lower_wrench.csv` e `poses.csv`. São resultados
  locais, não presumir que estejam no Git ou acessíveis pelo ChatGPT.
- **Pendentes:** implementar e verificar o arrasto geométrico, escolher
  o estimador, produzir a matriz comparativa e decidir se há dados
  experimentais suficientes para incluir a bancada física no artigo.
