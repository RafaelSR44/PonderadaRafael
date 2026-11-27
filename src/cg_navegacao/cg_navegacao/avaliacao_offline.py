"""Avaliação offline (sem ROS): Parte 1 x Parte 2 em vários mapas.

    ros2 run cg_navegacao avaliacao                       # mapas do pacote cg
    ros2 run cg_navegacao avaliacao src/cg/maps/1.csv ...  # mapas escolhidos

Para cada mapa, executa a exploração da Parte 2 com o robô simulado
(simulacao.py) e compara a rota obtida no mapa criado com a rota ótima da
Parte 1 (A* no mapa completo). Imprime uma tabela em Markdown.
"""

import re
import sys
from pathlib import Path
from typing import Optional

from .grade import ALVO, ROBO, caminho_para_direcoes, encontrar, transitavel_em
from .planejamento import ALGORITMOS
from .simulacao import RoboSimulado, carregar_csv, explorar


def avaliar(grade) -> dict:
    inicio, alvo = encontrar(grade, ROBO), encontrar(grade, ALVO)
    transitavel = transitavel_em(grade)
    buscas = {nome: algoritmo(inicio, alvo, transitavel) for nome, algoritmo in ALGORITMOS.items()}
    referencia = buscas['astar']

    completo = explorar(RoboSimulado(grade))
    rota = completo.rota()
    suficiente = explorar(RoboSimulado(grade), parar_quando_suficiente=True)
    rota_suficiente = suficiente.rota()

    def direcoes(resultado):
        return caminho_para_direcoes(resultado.caminho) if resultado.encontrou else None

    return {
        'custo_parte1': referencia.custo,
        'expandidos': {nome: b.nos_expandidos for nome, b in buscas.items()},
        'passos_exploracao': completo.passos,
        'celulas_mapeadas': len(completo.mapa.celulas),
        'passo_suficiente': completo.passo_mapa_suficiente,
        'custo_parte2': rota.custo,
        'rota_identica': direcoes(rota) == direcoes(referencia),
        'passos_modo_suficiente': suficiente.passos,
        'custo_modo_suficiente': rota_suficiente.custo,
    }


def _ordem_natural(caminho: Path):
    return [int(p) if p.isdigit() else p for p in re.split(r'(\d+)', caminho.stem)]


def _mapas_padrao() -> list[Path]:
    try:
        from ament_index_python.packages import get_package_share_directory
        pasta = Path(get_package_share_directory('cg')) / 'maps'
    except Exception:
        pasta = Path('src/cg/maps')
    return sorted(pasta.glob('*.csv'), key=_ordem_natural)


def main(argv: Optional[list[str]] = None) -> None:
    argv = sys.argv[1:] if argv is None else argv
    mapas = [Path(a) for a in argv if a != '--'] or _mapas_padrao()
    if not mapas:
        raise SystemExit('Nenhum mapa .csv encontrado.')
    print('| mapa | rota ótima (Parte 1) | nós expandidos BFS / Dijkstra / A* | '
          'passos de exploração | mapa suficiente no passo | rota no mapa criado | '
          'mesma rota | modo suficiente: passos / rota |')
    print('|---|---|---|---|---|---|---|---|')
    for caminho in mapas:
        r = avaliar(carregar_csv(caminho))
        e = r['expandidos']
        print(f"| {caminho.name} | {r['custo_parte1']} | "
              f"{e['bfs']} / {e['dijkstra']} / {e['astar']} | {r['passos_exploracao']} | "
              f"{r['passo_suficiente']} | {r['custo_parte2']} | "
              f"{'sim' if r['rota_identica'] else 'NÃO'} | "
              f"{r['passos_modo_suficiente']} / {r['custo_modo_suficiente']} |")


if __name__ == '__main__':
    main()
