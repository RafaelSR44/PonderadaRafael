"""Algoritmos de busca em grafos para encontrar a rota ótima até o alvo.

Todos operam sobre o grafo em grade descrito em `grade.py`: os vértices são as
células transitáveis e cada movimento (cima, baixo, esquerda, direita) custa 1.
O mapa é informado por um predicado `transitavel(celula) -> bool`, o que permite
usar exatamente o mesmo código com o mapa real (Parte 1) e com o mapa
construído pelo robô (Parte 2).

- BFS (busca em largura): visita os vértices em "camadas" de distância a
  partir do início. Com arestas de custo unitário, a primeira vez que o alvo é
  alcançado é sempre pelo menor caminho.
- Dijkstra: generaliza a BFS para custos não negativos usando uma fila de
  prioridade ordenada pelo custo acumulado g(n).
- A*: Dijkstra guiado por uma heurística h(n), ordenando por f(n) = g(n) + h(n).
  Aqui h é a distância de Manhattan até o alvo, que nunca superestima o custo
  real (admissível) e é consistente; por isso o A* também devolve o caminho
  ótimo, porém expandindo menos vértices.
"""

import heapq
import itertools
import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

from .grade import Celula, manhattan, vizinhos4

Transitavel = Callable[[Celula], bool]
CUSTO_PASSO = 1


@dataclass
class ResultadoBusca:
    """Resultado de uma busca: caminho (início -> alvo) e estatísticas."""

    algoritmo: str
    caminho: Optional[list[Celula]]
    nos_expandidos: int
    tempo_ms: float

    @property
    def encontrou(self) -> bool:
        return self.caminho is not None

    @property
    def custo(self) -> Optional[int]:
        """Número de movimentos da rota (arestas do caminho)."""
        return None if self.caminho is None else len(self.caminho) - 1


def _reconstruir(pai: dict, alvo: Celula) -> list[Celula]:
    """Refaz o caminho seguindo os ponteiros de pai do alvo até o início."""
    caminho = []
    atual: Optional[Celula] = alvo
    while atual is not None:
        caminho.append(atual)
        atual = pai[atual]
    caminho.reverse()
    return caminho


def _ms(inicio: float) -> float:
    return (time.perf_counter() - inicio) * 1000.0


def bfs(inicio: Celula, alvo: Celula, transitavel: Transitavel) -> ResultadoBusca:
    """Busca em largura (fila FIFO)."""
    t0 = time.perf_counter()
    pai: dict = {inicio: None}
    fila = deque([inicio])
    expandidos = 0
    while fila:
        atual = fila.popleft()
        expandidos += 1
        if atual == alvo:
            return ResultadoBusca('BFS', _reconstruir(pai, alvo), expandidos, _ms(t0))
        for _, vizinho in vizinhos4(atual):
            if vizinho not in pai and transitavel(vizinho):
                pai[vizinho] = atual
                fila.append(vizinho)
    return ResultadoBusca('BFS', None, expandidos, _ms(t0))


def dijkstra(inicio: Celula, alvo: Celula, transitavel: Transitavel) -> ResultadoBusca:
    """Dijkstra (fila de prioridade por custo acumulado g)."""
    t0 = time.perf_counter()
    custo = {inicio: 0}
    pai: dict = {inicio: None}
    desempate = itertools.count()  # mantém a ordem de inserção entre empates
    fila = [(0, next(desempate), inicio)]
    fechados = set()
    expandidos = 0
    while fila:
        g, _, atual = heapq.heappop(fila)
        if atual in fechados:
            continue  # entrada antiga (já havia caminho melhor)
        fechados.add(atual)
        expandidos += 1
        if atual == alvo:
            return ResultadoBusca('Dijkstra', _reconstruir(pai, alvo), expandidos, _ms(t0))
        for _, vizinho in vizinhos4(atual):
            if vizinho in fechados or not transitavel(vizinho):
                continue
            novo_custo = g + CUSTO_PASSO
            if novo_custo < custo.get(vizinho, math.inf):
                custo[vizinho] = novo_custo
                pai[vizinho] = atual
                heapq.heappush(fila, (novo_custo, next(desempate), vizinho))
    return ResultadoBusca('Dijkstra', None, expandidos, _ms(t0))


def a_estrela(inicio: Celula, alvo: Celula, transitavel: Transitavel) -> ResultadoBusca:
    """A* com heurística de Manhattan (admissível e consistente na grade).

    A fila é ordenada por (f, h, ordem de inserção): entre empates de f, expande
    primeiro quem está mais perto do alvo, e o contador torna tudo determinístico.
    """
    t0 = time.perf_counter()
    custo = {inicio: 0}
    pai: dict = {inicio: None}
    desempate = itertools.count()
    h0 = manhattan(inicio, alvo)
    fila = [(h0, h0, next(desempate), inicio)]
    fechados = set()
    expandidos = 0
    while fila:
        _, _, _, atual = heapq.heappop(fila)
        if atual in fechados:
            continue
        fechados.add(atual)
        expandidos += 1
        if atual == alvo:
            return ResultadoBusca('A*', _reconstruir(pai, alvo), expandidos, _ms(t0))
        for _, vizinho in vizinhos4(atual):
            if vizinho in fechados or not transitavel(vizinho):
                continue
            novo_custo = custo[atual] + CUSTO_PASSO
            if novo_custo < custo.get(vizinho, math.inf):
                custo[vizinho] = novo_custo
                pai[vizinho] = atual
                h = manhattan(vizinho, alvo)
                heapq.heappush(fila, (novo_custo + h, h, next(desempate), vizinho))
    return ResultadoBusca('A*', None, expandidos, _ms(t0))


ALGORITMOS: dict[str, Callable[[Celula, Celula, Transitavel], ResultadoBusca]] = {
    'bfs': bfs,
    'dijkstra': dijkstra,
    'astar': a_estrela,
}
