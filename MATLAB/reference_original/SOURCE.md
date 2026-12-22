# Origem da referencia

Arquivos `.m` copiados em 2026-10-10 de:

```text
/home/lima/MATLAB-Drive-UFMG/research/tether/tether_static
```

O diretorio de origem nao e um checkout Git. Estes arquivos sao preservados
sem adaptacoes; a integracao com o Gazebo esta em `../gazebo_validation/`.

Modelo identificado em `view3D.m`:

```text
lambda = T0 / (rho*g)
z(r) = lambda*cosh((r-r0)/lambda) + z0
azimuth = atan2(y,x)
```

Na adaptacao deste projeto, `T0` e interpretado como a componente horizontal
constante da tensao, os endpoints sao medidos no Gazebo e os eixos permanecem
no frame global ENU.

