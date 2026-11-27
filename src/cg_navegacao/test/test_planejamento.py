"""Testes da Parte 1: algoritmos de busca no grafo em grade."""

import pytest
from conftest import PASTA_MAPAS

from cg_navegacao.grade import (ALVO, ROBO, caminho_para_direcoes, direcoes_para_caminho,
                                encontrar, manhattan, transitavel_em)
from cg_navegacao.planejamento import ALGORITMOS, a_estrela, bfs
from cg_navegacao.simulacao import carregar_csv

MAPAS = sorted(PASTA_MAPAS.glob('*.csv'))


def grade_de(texto: str):
    return [list(linha.strip()) for linha in texto.strip().splitlines()]


def caminho_valido(grade, caminho, inicio, alvo) -> bool:
    transitavel = transitavel_em(grade)
    return (caminho[0] == inicio and caminho[-1] == alvo
            and all(transitavel(c) for c in caminho)
            and all(manhattan(a, b) == 1 for a, b in zip(caminho, caminho[1:])))


def test_existem_mapas_para_testar():
    assert len(MAPAS) >= 10


@pytest.mark.parametrize('nome', sorted(ALGORITMOS))
def test_desvia_da_parede(nome):
    grade = grade_de("""
        bbbbbbb
        brfbftb
        bfbbfbb
        bfffffb
        bbbbbbb
    """)
    inicio, alvo = encontrar(grade, ROBO), encontrar(grade, ALVO)
    resultado = ALGORITMOS[nome](inicio, alvo, transitavel_em(grade))
    assert resultado.custo == 8
    assert caminho_valido(grade, resultado.caminho, inicio, alvo)


@pytest.mark.parametrize('nome', sorted(ALGORITMOS))
def test_alvo_inalcancavel(nome):
    grade = grade_de("""
        bbbbb
        brbtb
        bbbbb
    """)
    resultado = ALGORITMOS[nome](encontrar(grade, ROBO), encontrar(grade, ALVO),
                                 transitavel_em(grade))
    assert not resultado.encontrou and resultado.custo is None


@pytest.mark.parametrize('mapa', MAPAS, ids=lambda p: p.name)
def test_algoritmos_concordam_no_custo_otimo(mapa):
    grade = carregar_csv(mapa)
    inicio, alvo = encontrar(grade, ROBO), encontrar(grade, ALVO)
    resultados = {nome: alg(inicio, alvo, transitavel_em(grade))
                  for nome, alg in ALGORITMOS.items()}
    assert len({r.custo for r in resultados.values()}) == 1
    for resultado in resultados.values():
        assert caminho_valido(grade, resultado.caminho, inicio, alvo)
    # A* com heurística consistente nunca expande mais nós que a BFS
    assert resultados['astar'].nos_expandidos <= resultados['bfs'].nos_expandidos


def test_mapa_aberto_custo_igual_manhattan():
    grade = carregar_csv(PASTA_MAPAS / 'test.csv')
    inicio, alvo = encontrar(grade, ROBO), encontrar(grade, ALVO)
    assert a_estrela(inicio, alvo, transitavel_em(grade)).custo == manhattan(inicio, alvo)
    assert bfs(inicio, alvo, transitavel_em(grade)).custo == manhattan(inicio, alvo)


def test_conversao_entre_caminho_e_direcoes():
    caminho = [(1, 1), (2, 1), (2, 2), (1, 2), (1, 1)]
    direcoes = caminho_para_direcoes(caminho)
    assert direcoes == ['down', 'right', 'up', 'left']
    assert direcoes_para_caminho((1, 1), direcoes) == caminho
