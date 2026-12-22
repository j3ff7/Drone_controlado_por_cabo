# Catenaria estatica Gazebo x MATLAB

Este diretorio contem uma copia local da referencia matematica e a adaptacao
usada para comparar a baseline Gazebo deste projeto. A arvore original em
`/home/lima/MATLAB-Drive-UFMG/research/tether/tether_static` nao e alterada.

- `reference_original/`: copia dos arquivos `.m` da referencia em 2026-10-10.
- `gazebo_validation/`: solver e pos-processamento adaptados aos frames,
  endpoints e parametros medidos na simulacao.

O modelo analitico considera um cabo perfeitamente flexivel, inextensivel,
com peso uniforme e sem contato. O parametro `lambda` da referencia satisfaz

```text
lambda = H / (rho * g)
```

onde `H` e a componente horizontal constante da tensao. Os pontos do Gazebo
sao ordenados do endpoint terrestre para o drone antes da comparacao.

Execute a automacao pela raiz do repositorio:

```bash
./tools/run_tether_catenary_validation.sh baseline
```

O Gazebo/PX4 deve estar em execucao e em equilibrio antes da captura.

