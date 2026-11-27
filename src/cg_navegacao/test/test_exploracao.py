"""Testes da Parte 2: exploração, mapeamento e comprovação da rota."""

import random

import pytest
from conftest import PASTA_MAPAS

from cg_navegacao.exploracao import Explorador
from cg_navegacao.grade import (ALVO, LIVRE, PAREDE, ROBO, caminho_para_direcoes,
                                transitavel_em)
from cg_navegacao.planejamento import a_estrela
from cg_navegacao.simulacao import RoboSimulado, carregar_csv, explorar

MAPAS = sorted(PASTA_MAPAS.glob('*.csv'))


def gerar_labirinto(semente: int, tamanho: int = 29):
    """Labirinto perfeito por DFS (mesma ideia de generate_maze.py), com o alvo
    em uma célula livre aleatória para que sempre seja alcançável."""
    aleatorio = random.Random(semente)
    grade = [[PAREDE] * tamanho for _ in range(tamanho)]
    grade[1][1] = LIVRE
    pilha = [(1, 1)]
    while pilha:
        i, j = pilha[-1]
        vizinhos = [(i + di, j + dj) for di, dj in ((0, 2), (0, -2), (2, 0), (-2, 0))
                    if 0 < i + di < tamanho - 1 and 0 < j + dj < tamanho - 1
                    and grade[i + di][j + dj] == PAREDE]
        if not vizinhos:
            pilha.pop()
            continue
        ni, nj = aleatorio.choice(vizinhos)
        grade[ni][nj] = LIVRE
        grade[(i + ni) // 2][(j + nj) // 2] = LIVRE
        pilha.append((ni, nj))
    livres = [(i, j) for i in range(tamanho) for j in range(tamanho)
              if grade[i][j] == LIVRE and (i, j) != (1, 1)]
    ai, aj = aleatorio.choice(livres)
    grade[1][1], grade[ai][aj] = ROBO, ALVO
    return grade


def verificar_comprovacao(grade):
    """Mapeia com o robô simulado e confere tudo o que a Parte 2 comprova."""
    robo = RoboSimulado(grade)
    inicio, alvo = robo.posicao, robo.alvo
    explorador = explorar(robo)

    assert not robo.venceu, 'o robô não deve entrar no alvo durante a exploração'
    assert explorador.mapa.alvo == (alvo[0] - inicio[0], alvo[1] - inicio[1])

    # mapa criado sem nenhum erro em relação ao mapa real
    for (i, j), valor in explorador.mapa.celulas.items():
        real = grade[i + inicio[0]][j + inicio[1]]
        assert valor == (LIVRE if real == ROBO else real)

    # rota do mapa criado == rota da Parte 1 (mesmo A* no mapa completo)
    referencia = a_estrela(inicio, alvo, transitavel_em(grade))
    rota = explorador.rota()
    assert caminho_para_direcoes(rota.caminho) == caminho_para_direcoes(referencia.caminho)

    # certificado de suficiência
    assert explorador.certificado() == (referencia.custo, referencia.custo)
    assert explorador.passo_mapa_suficiente is not None

    # reproduzir a rota a partir do início leva ao alvo (vitória)
    robo_novo = RoboSimulado(grade)
    for direcao in caminho_para_direcoes(rota.caminho):
        assert robo_novo.mover(direcao)
    assert robo_novo.venceu and robo_novo.movimentos == referencia.custo
    return explorador, referencia


@pytest.mark.parametrize('mapa', MAPAS, ids=lambda p: p.name)
def test_mapa_criado_reproduz_rota_da_parte1(mapa):
    verificar_comprovacao(carregar_csv(mapa))


@pytest.mark.parametrize('semente', range(30))
def test_labirintos_aleatorios(semente):
    verificar_comprovacao(gerar_labirinto(semente))


@pytest.mark.parametrize('mapa', MAPAS, ids=lambda p: p.name)
def test_modo_suficiente_para_antes_e_mantem_rota_otima(mapa):
    grade = carregar_csv(mapa)
    completo, referencia = verificar_comprovacao(grade)
    robo = RoboSimulado(grade)
    parcial = explorar(robo, parar_quando_suficiente=True)
    assert not robo.venceu
    assert parcial.passos <= completo.passos
    assert parcial.rota().custo == referencia.custo


def test_alvo_inalcancavel_explora_tudo_sem_rota():
    grade = [list(linha) for linha in (
        'bbbbbb',
        'brbtbb',
        'bffbbb',
        'bbbbbb',
    )]
    robo = RoboSimulado(grade)
    explorador = explorar(robo)
    assert explorador.mapa.alvo is not None  # avistado na diagonal, mas murado
    assert not explorador.rota().encontrou
    assert explorador.passo_mapa_suficiente is None


def test_leitura_inconsistente_e_detectada():
    grade = carregar_csv(PASTA_MAPAS / '1.csv')
    robo = RoboSimulado(grade)
    explorador = Explorador()
    explorador.registrar_leitura(robo.sensores())
    assert explorador.leitura_consistente(robo.sensores())
    adulterada = dict(robo.sensores(), up_left=LIVRE if robo.sensores()['up_left'] == PAREDE
                      else PAREDE)
    assert not explorador.leitura_consistente(adulterada)


def test_alvo_nunca_e_usado_como_passagem_na_exploracao():
    # o único caminho para a região da direita passa pelo alvo
    grade = [list(linha) for linha in (
        'bbbbbbbbb',
        'brfftfffb',
        'bbbbbbbbb',
    )]
    robo = RoboSimulado(grade)
    explorador = explorar(robo)
    assert not robo.venceu
    assert explorador.rota().custo == 3
    assert explorador.mapa.valor((0, 4)) == '?'  # depois do alvo: nunca explorado
