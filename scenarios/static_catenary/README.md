# Catenaria estatica: Gazebo x MATLAB

Este fixture compara o tether existente, sem alterar seu modelo, com a
solucao analitica MATLAB para:

```text
ancora inferior = (0, 0, 0) m
alvo superior   = (0, 1.5, 2.0) m
T0 MATLAB       = H = 2.0 N
```

O world inclui `model://cabo`, fixa `raiz_cabo` ao mundo e conduz
`ponta_cabo` ate o alvo com uma forca translacional spring-damper limitada.
Nao existe restricao de orientacao nem torque corretivo. A rampa de 30 s evita
aplicar impulsivamente a configuracao quase singular ao DART.

O frame `tether_lower_sensor_frame` esta na origem e
`tether_upper_sensor_frame` esta no alvo. Ambos possuem a mesma orientacao do
frame world. O poste e apenas visual e fica afastado do cabo.

## Execucao automatica

```bash
cd /home/lima/codes/ic/drone-cabo
./tools/run_static_catenary_validation.sh
```

Para escolher o diretorio de resultados:

```bash
./tools/run_static_catenary_validation.sh \
  results/static_catenary/minha_execucao
```

## Visualizacao

```bash
cd /home/lima/codes/ic/drone-cabo
bash tools/build_static_catenary_fixture.sh
export GZ_SIM_RESOURCE_PATH="$PWD/src/pacote_do_drone/models/models_sim:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
gz sim -r scenarios/static_catenary/world.sdf
```

## Medicao

As tangentes apontam da ancora inferior para o ponto superior. Elas sao
estimadas por PCA nas origens das joints contidas em uma janela de `0.15 m`:

```text
inferior: segment_1 ... segment_4
superior: segment_48 ... segment_50 e ponta_cabo
```

O gravador usa a media de 40 amostras separadas por 0.5 s e tambem mede o
movimento durante essa janela. Azimute e elevacao seguem:

```text
az = atan2(t_y, t_x)
el = atan2(t_z, hypot(t_x, t_y))
```

## Limitacao geometrica conhecida

A distancia entre os alvos e exatamente `2.5 m`, igual ao comprimento nominal
do tether. Com `rho=0.04 kg/m`, `g=9.8 m/s2` e `H=2 N`, a catenaria MATLAB tem
comprimento `2.5032486 m`. Portanto, as duas configuracoes nao podem coincidir
exatamente sem alongar o tether em `3.2486 mm` ou alterar um endpoint.

No resultado de referencia
`results/static_catenary/final_diagnostic_20261010`, o DART nao abortou, mas a
restricao superior saturou em `6 N`, ficou a `10.39 mm` do alvo e a cadeia
oscilou ate `2.79 mm` na janela observada. Esse resultado e diagnostico e nao
constitui equilibrio estatico.
