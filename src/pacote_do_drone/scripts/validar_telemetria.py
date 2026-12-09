#!/usr/bin/env python3
"""
Compara a telemetria da simulação com poste e com drone em pairamento.

Exemplo:
python3 validar_telemetria.py

Para comparar um único par:
python3 validar_telemetria.py \
    --poste telemetria_001.csv \
    --drone pose_01.csv \
    --estabilizacao-drone 5 \
    --saida resultados_validacao

O script:
- descarta os primeiros segundos configurados separadamente para cada arquivo;
- compara magnitudes de força na âncora e na ponta;
- calcula média, desvio padrão, mínimo, máximo e coeficiente de variação;
- analisa a variação da posição do drone;
- gera CSVs de métricas e gráficos PNG.

Observação:
Os ângulos dos dois coletores têm referenciais/nomenclaturas diferentes.
Por isso, o script apresenta estatísticas angulares separadamente, mas não
calcula diferença angular direta entre poste e drone.
"""

import argparse
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


RAIZ_PROJETO = Path(__file__).resolve().parents[3]
POSES_POSTE = {
    "pose_01": "pose_01_x0_y0",
    "pose_02": "pose_02_xm0_2_y0",
    "pose_03": "pose_03_xm0_4_y0",
    "pose_04": "pose_04_xm0_6_y0",
    "pose_05": "pose_05_xm0_2_y0_5",
    "pose_06": "pose_06_xm0_2_ym0_5",
}


def carregar_csv(caminho, nome):
    caminho = Path(caminho).expanduser()
    if not caminho.is_file():
        raise FileNotFoundError(f"Arquivo {nome} não encontrado: {caminho}")

    # Os CSVs fornecidos usam vírgula como separador e ponto decimal.
    df = pd.read_csv(caminho)
    if df.empty:
        raise ValueError(f"O arquivo {nome} está vazio: {caminho}")

    return df


def escolher_coluna(df, alternativas, descricao, obrigatoria=True):
    for coluna in alternativas:
        if coluna in df.columns:
            return coluna
    if obrigatoria:
        raise ValueError(
            f"Não encontrei a coluna de {descricao}. "
            f"Procurei: {alternativas}\n"
            f"Colunas disponíveis: {list(df.columns)}"
        )
    return None


def preparar_dados(df, tipo, segundos_estabilizacao):
    """Padroniza nomes de tempo, forças e variáveis de posição/ângulo."""
    if tipo == "poste":
        tempo = escolher_coluna(
            df, ["sim_time_s", "time_s"], "tempo do poste"
        )
        anchor = escolher_coluna(
            df, ["anchor_force_norm_N", "anchor_force_norm"],
            "magnitude da força na âncora"
        )
        tip = escolher_coluna(
            df, ["tip_force_norm_N", "tip_force_norm"],
            "magnitude da força na ponta"
        )
        angulos = {
            "roll_raiz_rad": "root_segment1_roll_rad",
            "pitch_raiz_rad": "root_segment1_pitch_rad",
            "yaw_raiz_rad": "root_segment1_yaw_rad",
            "eixo1_junta_ponta_rad": "last_segment_tip_axis1_rad",
            "eixo2_junta_ponta_rad": "last_segment_tip_axis2_rad",
        }
        posicoes = {}
    else:
        tempo = escolher_coluna(df, ["time_s", "sim_time_s"], "tempo do drone")
        anchor = escolher_coluna(
            df, ["anchor_force_norm", "anchor_force_norm_N"],
            "magnitude da força na âncora"
        )
        tip = escolher_coluna(
            df, ["tip_force_norm", "tip_force_norm_N"],
            "magnitude da força na ponta"
        )
        angulos = {
            "alpha_drone_rad": "alpha_d_rad",
            "beta_drone_rad": "beta_d_rad",
            "roll_raiz_rad": "root_segment1_roll_rad",
            "pitch_raiz_rad": "root_segment1_pitch_rad",
            "yaw_raiz_rad": "root_segment1_yaw_rad",
            "alpha_ponta_rad": "alpha_p_rad",
            "beta_ponta_rad": "beta_p_rad",
        }
        posicoes = {
            "drone_x_m": "drone_pose_x",
            "drone_y_m": "drone_pose_y",
            "drone_z_m": "drone_pose_z",
        }

    resultado = pd.DataFrame()
    resultado["tempo_s"] = pd.to_numeric(df[tempo], errors="coerce")
    resultado["tensao_ancora_N"] = pd.to_numeric(df[anchor], errors="coerce")
    resultado["tensao_ponta_N"] = pd.to_numeric(df[tip], errors="coerce")

    for nome, coluna in angulos.items():
        if coluna in df.columns:
            resultado[nome] = pd.to_numeric(df[coluna], errors="coerce")

    for nome, coluna in posicoes.items():
        if coluna in df.columns:
            resultado[nome] = pd.to_numeric(df[coluna], errors="coerce")

    resultado = resultado.replace([np.inf, -np.inf], np.nan)
    resultado = resultado.dropna(subset=[
        "tempo_s", "tensao_ancora_N", "tensao_ponta_N"
    ])
    resultado = resultado.sort_values("tempo_s").reset_index(drop=True)

    if resultado.empty:
        raise ValueError(f"Não há amostras válidas no arquivo {tipo}.")

    # O tempo pode começar em qualquer valor absoluto. O corte é relativo
    # ao primeiro instante registrado no próprio arquivo.
    resultado["tempo_relativo_s"] = (
        resultado["tempo_s"] - resultado["tempo_s"].iloc[0]
    )
    resultado = resultado[
        resultado["tempo_relativo_s"] >= segundos_estabilizacao
    ].copy()

    if len(resultado) < 2:
        raise ValueError(
            f"Após descartar {segundos_estabilizacao:.1f} s de estabilização, "
            f"restaram menos de duas amostras no arquivo {tipo}. "
            "Reduza --estabilizacao ou faça uma coleta mais longa."
        )

    resultado["tempo_relativo_s"] -= segundos_estabilizacao
    return resultado.reset_index(drop=True)


def estatisticas_serie(serie):
    serie = pd.to_numeric(serie, errors="coerce").dropna()
    if serie.empty:
        return {
            "amostras": 0, "media": np.nan, "desvio_padrao": np.nan,
            "minimo": np.nan, "maximo": np.nan, "cv_percentual": np.nan,
        }

    media = serie.mean()
    desvio = serie.std(ddof=1) if len(serie) > 1 else 0.0
    cv = abs(desvio / media) * 100 if abs(media) > 1e-12 else np.nan

    return {
        "amostras": int(len(serie)),
        "media": float(media),
        "desvio_padrao": float(desvio),
        "minimo": float(serie.min()),
        "maximo": float(serie.max()),
        "cv_percentual": float(cv) if np.isfinite(cv) else np.nan,
    }


def montar_metricas(dados, nome):
    linhas = []
    colunas = [
        ("tensao_ancora_N", "Tensão na âncora (N)"),
        ("tensao_ponta_N", "Tensão na ponta (N)"),
    ]

    for coluna, descricao in colunas:
        stats = estatisticas_serie(dados[coluna])
        linhas.append({"configuracao": nome, "grandeza": descricao, **stats})

    for coluna in dados.columns:
        if coluna.endswith("_m") or coluna.endswith("_rad"):
            stats = estatisticas_serie(dados[coluna])
            linhas.append({
                "configuracao": nome,
                "grandeza": coluna,
                **stats,
            })

    return linhas


def imprimir_comparacao(metricas, poste, drone):
    tabela = pd.DataFrame(metricas)
    print("\n=== MÉTRICAS APÓS O PERÍODO DE ESTABILIZAÇÃO ===")
    print(
        tabela.to_string(
            index=False,
            formatters={
                "media": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "desvio_padrao": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "minimo": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "maximo": lambda x: f"{x:.6f}" if pd.notna(x) else "-",
                "cv_percentual": lambda x: f"{x:.2f}%" if pd.notna(x) else "-",
            },
        )
    )

    print("\n=== DIFERENÇA DAS TENSÕES MÉDIAS: DRONE EM RELAÇÃO AO POSTE ===")
    for coluna, nome in [
        ("tensao_ancora_N", "Âncora"),
        ("tensao_ponta_N", "Ponta"),
    ]:
        media_poste = estatisticas_serie(poste[coluna])["media"]
        media_drone = estatisticas_serie(drone[coluna])["media"]
        if abs(media_poste) > 1e-12:
            diferenca = (media_drone - media_poste) / abs(media_poste) * 100
            print(
                f"{nome}: poste={media_poste:.6f} N | "
                f"drone={media_drone:.6f} N | diferença={diferenca:+.2f}%"
            )


def gerar_graficos(poste, drone, pasta_saida):
    pasta_saida.mkdir(parents=True, exist_ok=True)

    # Gráfico das tensões
    fig, eixos = plt.subplots(2, 1, figsize=(11, 8), sharex=False)
    for eixo, coluna, titulo in [
        (eixos[0], "tensao_ancora_N", "Tensão na âncora"),
        (eixos[1], "tensao_ponta_N", "Tensão na ponta"),
    ]:
        eixo.plot(
            poste["tempo_relativo_s"], poste[coluna],
            label="Poste", linewidth=1.2
        )
        eixo.plot(
            drone["tempo_relativo_s"], drone[coluna],
            label="Drone", linewidth=1.2
        )
        eixo.set_title(titulo)
        eixo.set_ylabel("Força (N)")
        eixo.set_xlabel("Tempo após estabilização (s)")
        eixo.grid(True, alpha=0.3)
        eixo.legend()
    fig.tight_layout()
    fig.savefig(pasta_saida / "comparacao_tensoes.png", dpi=160)
    plt.close(fig)

    # Posição do drone, se as colunas existirem
    pos_cols = ["drone_x_m", "drone_y_m", "drone_z_m"]
    presentes = [c for c in pos_cols if c in drone.columns]
    if presentes:
        fig, eixos = plt.subplots(
            len(presentes), 1, figsize=(10, 3 * len(presentes)), sharex=True
        )
        if len(presentes) == 1:
            eixos = [eixos]
        for eixo, coluna in zip(eixos, presentes):
            eixo.plot(
                drone["tempo_relativo_s"], drone[coluna],
                label=coluna, linewidth=1.2
            )
            eixo.set_ylabel("Posição (m)")
            eixo.set_title(coluna)
            eixo.grid(True, alpha=0.3)
        eixos[-1].set_xlabel("Tempo após estabilização (s)")
        fig.tight_layout()
        fig.savefig(pasta_saida / "posicao_drone.png", dpi=160)
        plt.close(fig)

    # Ângulos de cada configuração em gráficos separados:
    # não se presume que os referenciais angulares sejam equivalentes.
    for nome, dados in [("poste", poste), ("drone", drone)]:
        colunas = [c for c in dados.columns if c.endswith("_rad")]
        if not colunas:
            continue
        fig, eixos = plt.subplots(
            len(colunas), 1,
            figsize=(10, 2.8 * len(colunas)),
            sharex=True
        )
        if len(colunas) == 1:
            eixos = [eixos]
        for eixo, coluna in zip(eixos, colunas):
            eixo.plot(
                dados["tempo_relativo_s"], dados[coluna],
                linewidth=1.1
            )
            eixo.set_ylabel("rad")
            eixo.set_title(coluna)
            eixo.grid(True, alpha=0.3)
        eixos[-1].set_xlabel("Tempo após estabilização (s)")
        fig.tight_layout()
        fig.savefig(pasta_saida / f"angulos_{nome}.png", dpi=160)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Compara telemetria do drone com as poses de poste da mission_002. "
            "Sem --poste/--drone, processa automaticamente as seis poses."
        )
    )
    parser.add_argument("--poste", help="CSV da simulação com poste (comparação individual)")
    parser.add_argument("--drone", help="CSV da simulação com drone (comparação individual)")
    parser.add_argument(
        "--mission-dir", type=Path,
        default=RAIZ_PROJETO / "results/validation/mission_002",
        help="Pasta com pose_XX.csv (padrão: results/validation/mission_002).",
    )
    parser.add_argument(
        "--poste-dir", type=Path,
        default=RAIZ_PROJETO / "results/validation_poste/poses_10s",
        help="Pasta com as subpastas de telemetria do poste.",
    )
    parser.add_argument(
        "--estabilizacao-poste", type=float, default=0.0,
        help="Segundos iniciais descartados do CSV do poste (padrão: 0)."
    )
    parser.add_argument(
        "--estabilizacao-drone", type=float, default=5.0,
        help="Segundos iniciais descartados do CSV do drone (padrão: 5)."
    )
    parser.add_argument(
        "--saida", type=Path, default=None,
        help=(
            "Pasta de saída. No modo automático, usa "
            "mission-dir/comparacao_poste; no modo individual, "
            "usa resultados_validacao."
        )
    )
    args = parser.parse_args()

    if bool(args.poste) != bool(args.drone):
        parser.error("Informe --poste e --drone juntos para comparar um único par.")
    if args.estabilizacao_poste < 0 or args.estabilizacao_drone < 0:
        parser.error("Os tempos de estabilização não podem ser negativos.")

    if args.poste:
        pares = [(Path(args.poste).expanduser(), Path(args.drone).expanduser())]
        pasta_base_saida = args.saida or Path("resultados_validacao")
        saidas = [pasta_base_saida.expanduser()]
    else:
        pasta_missao = args.mission_dir.expanduser()
        pasta_postes = args.poste_dir.expanduser()
        pares = []
        saidas = []
        for pose, pasta_poste in POSES_POSTE.items():
            pares.append((
                pasta_postes / pasta_poste / "telemetria_001.csv",
                pasta_missao / f"{pose}.csv",
            ))
            saidas.append(args.saida.expanduser() / pose if args.saida else
                          pasta_missao / "comparacao_poste" / pose)

    for (arquivo_poste, arquivo_drone), pasta_saida in zip(pares, saidas):
        print(f"\n### Comparação {arquivo_drone.stem} ###")
        poste_bruto = carregar_csv(arquivo_poste, "poste")
        drone_bruto = carregar_csv(arquivo_drone, "drone")

        poste = preparar_dados(
            poste_bruto, "poste", args.estabilizacao_poste
        )
        drone = preparar_dados(
            drone_bruto, "drone", args.estabilizacao_drone
        )

        pasta_saida.mkdir(parents=True, exist_ok=True)
        metricas = (
            montar_metricas(poste, "Poste")
            + montar_metricas(drone, "Drone")
        )
        tabela = pd.DataFrame(metricas)
        tabela.to_csv(pasta_saida / "metricas_comparacao.csv", index=False)

        # Salva também os trechos efetivamente usados na análise.
        poste.to_csv(pasta_saida / "poste_apos_estabilizacao.csv", index=False)
        drone.to_csv(pasta_saida / "drone_apos_estabilizacao.csv", index=False)

        imprimir_comparacao(metricas, poste, drone)
        gerar_graficos(poste, drone, pasta_saida)

        print("\n=== DURAÇÃO ANALISADA ===")
        print(
            f"Poste: {poste['tempo_relativo_s'].iloc[-1]:.2f} s "
            f"({len(poste)} amostras)"
        )
        print(
            f"Drone: {drone['tempo_relativo_s'].iloc[-1]:.2f} s "
            f"({len(drone)} amostras)"
        )
        print(f"\nResultados salvos em: {pasta_saida.resolve()}")
        print("Arquivos: metricas_comparacao.csv, comparacao_tensoes.png,")
        print("          posicao_drone.png (se houver posição),")
        print("          angulos_poste.png, angulos_drone.png e CSVs filtrados.")


if __name__ == "__main__":
    try:
        main()
    except Exception as erro:
        print(f"\nERRO: {erro}", file=sys.stderr)
        sys.exit(1)
