"""Parte 2 — exploração autônoma e mapeamento do labirinto.

O robô NÃO conhece o mapa. A cada passo ele:
  1. lê os 8 sensores ao seu redor e anota as células no mapa parcial;
  2. procura, com uma BFS sobre o mapa parcial, a FRONTEIRA mais próxima —
     uma célula livre já conhecida que ainda tem algum vizinho desconhecido;
  3. dá um passo em direção a ela e repete (replaneja a cada passo).

A exploração termina quando não existe mais fronteira alcançável: todas as
células livres alcançáveis — e as paredes que as cercam — estão no mapa.

O alvo é anotado assim que aparece nos sensores, mas o robô não entra nele
durante a exploração (no simulador, entrar no alvo encerra o jogo).

O mapa é guardado em coordenadas relativas à posição inicial do robô, (0, 0):
o robô não precisa saber onde está no mapa absoluto.

Certificado de suficiência
--------------------------
Com o alvo já avistado, comparamos duas distâncias do início até o alvo:
  * d_conhecido: menor rota usando só células sabidamente livres. É uma rota
    real, logo d_real <= d_conhecido;
  * d_otimista: menor rota supondo que toda célula desconhecida é livre. Toda
    rota real usa apenas células livres ou desconhecidas, logo
    d_otimista <= d_real.
Se d_conhecido == d_otimista, então d_real == d_conhecido: o mapa criado já
contém uma rota ótima, ou seja, é suficiente para reproduzir a rota da Parte 1.
"""

from collections import deque
from typing import Mapping, Optional

from .grade import (ALVO, DESCONHECIDO, DIRECOES, LIVRE, PAREDE, ROBO, SENSORES,
                    Celula, Grade, direcao_entre, somar, vizinhos4)
from .planejamento import ResultadoBusca, a_estrela, bfs


def normalizar_leitura(valor: str) -> str:
    """Converte o texto de um sensor em um valor de célula do mapa."""
    valor = (valor or '').strip().lower()
    if valor in (LIVRE, PAREDE, ALVO):
        return valor
    if valor == ROBO:
        return LIVRE
    return PAREDE  # valor inesperado: tratado como obstáculo (conservador)


class MapaParcial:
    """Mapa construído pelo robô: dicionário célula -> valor ('b', 'f', 't')."""

    def __init__(self) -> None:
        self.celulas: dict[Celula, str] = {}
        self.alvo: Optional[Celula] = None

    def valor(self, celula: Celula) -> str:
        return self.celulas.get(celula, DESCONHECIDO)

    def conhecida(self, celula: Celula) -> bool:
        return celula in self.celulas

    def livre(self, celula: Celula) -> bool:
        return self.celulas.get(celula) == LIVRE

    def transitavel(self, celula: Celula) -> bool:
        """Usado no planejamento da rota final: células livres e o alvo."""
        return self.celulas.get(celula) in (LIVRE, ALVO)

    def anotar(self, celula: Celula, valor: str) -> None:
        self.celulas[celula] = valor
        if valor == ALVO:
            self.alvo = celula

    def limites(self) -> tuple[int, int, int, int]:
        """(linha mínima, linha máxima, coluna mínima, coluna máxima)."""
        linhas = [c[0] for c in self.celulas]
        colunas = [c[1] for c in self.celulas]
        return min(linhas), max(linhas), min(colunas), max(colunas)

    def para_grade(self) -> tuple[Grade, Celula]:
        """Matriz do retângulo conhecido e a coordenada relativa de grade[0][0]."""
        lmin, lmax, cmin, cmax = self.limites()
        grade = [[DESCONHECIDO] * (cmax - cmin + 1) for _ in range(lmax - lmin + 1)]
        for (i, j), valor in self.celulas.items():
            grade[i - lmin][j - cmin] = valor
        return grade, (lmin, cmin)


class Explorador:
    """Estratégia de exploração por fronteiras (independente do ROS).

    Uso: registrar_leitura(sensores) -> proximo_movimento() -> mover o robô ->
    confirmar_movimento(direcao) -> ... até proximo_movimento() devolver None.
    """

    def __init__(self, parar_quando_suficiente: bool = False) -> None:
        self.mapa = MapaParcial()
        self.inicio: Celula = (0, 0)
        self.posicao: Celula = self.inicio
        self.mapa.anotar(self.inicio, LIVRE)
        self.trajeto: list[Celula] = [self.inicio]
        self.parar_quando_suficiente = parar_quando_suficiente
        self.passo_alvo_avistado: Optional[int] = None
        self.passo_mapa_suficiente: Optional[int] = None

    @property
    def passos(self) -> int:
        """Movimentos executados até agora."""
        return len(self.trajeto) - 1

    # --- percepção -----------------------------------------------------------
    def leitura_consistente(self, leitura: Mapping[str, str]) -> bool:
        """Confere a leitura com o que já é conhecido (paredes não mudam).

        Uma divergência indica leitura atrasada (mensagem publicada antes do
        último movimento) ou erro de localização.
        """
        for campo, delta in SENSORES.items():
            conhecido = self.mapa.celulas.get(somar(self.posicao, delta))
            if conhecido is not None and conhecido != normalizar_leitura(leitura[campo]):
                return False
        return True

    def registrar_leitura(self, leitura: Mapping[str, str]) -> None:
        """Anota no mapa as 8 células vizinhas informadas pelos sensores."""
        for campo, delta in SENSORES.items():
            self.mapa.anotar(somar(self.posicao, delta), normalizar_leitura(leitura[campo]))
        if self.mapa.alvo is not None and self.passo_alvo_avistado is None:
            self.passo_alvo_avistado = self.passos
        if self.passo_mapa_suficiente is None and self.mapa_suficiente():
            self.passo_mapa_suficiente = self.passos

    # --- decisão ---------------------------------------------------------------
    def eh_fronteira(self, celula: Celula) -> bool:
        """Célula livre conhecida com pelo menos um vizinho desconhecido."""
        return self.mapa.livre(celula) and any(
            not self.mapa.conhecida(vizinho) for _, vizinho in vizinhos4(celula))

    def fronteiras(self) -> list[Celula]:
        """Fronteiras alcançáveis a partir da posição atual."""
        return [c for c in self._alcancaveis() if self.eh_fronteira(c)]

    def _alcancaveis(self) -> list[Celula]:
        vistos = {self.posicao}
        fila = deque([self.posicao])
        while fila:
            atual = fila.popleft()
            for _, vizinho in vizinhos4(atual):
                if vizinho not in vistos and self.mapa.livre(vizinho):
                    vistos.add(vizinho)
                    fila.append(vizinho)
        return list(vistos)

    def proximo_movimento(self) -> Optional[str]:
        """Primeiro passo rumo à fronteira mais próxima (None = terminou).

        BFS a partir da posição atual, andando só por células livres conhecidas
        (o alvo não entra na busca). A primeira fronteira retirada da fila é a
        mais próxima; voltamos pelos ponteiros de pai até o primeiro passo.
        """
        if self.parar_quando_suficiente and self.passo_mapa_suficiente is not None:
            return None
        pai: dict = {self.posicao: None}
        fila = deque([self.posicao])
        while fila:
            atual = fila.popleft()
            if atual != self.posicao and self.eh_fronteira(atual):
                while pai[atual] != self.posicao:
                    atual = pai[atual]
                return direcao_entre(self.posicao, atual)
            for _, vizinho in vizinhos4(atual):
                if vizinho not in pai and self.mapa.livre(vizinho):
                    pai[vizinho] = atual
                    fila.append(vizinho)
        return None

    def confirmar_movimento(self, direcao: str) -> None:
        """Atualiza a posição (odometria) após um movimento bem-sucedido."""
        destino = somar(self.posicao, DIRECOES[direcao])
        if not self.mapa.livre(destino):
            raise ValueError(f'Movimento {direcao} leva a {destino}, que não é livre')
        self.posicao = destino
        self.trajeto.append(destino)

    # --- prova de suficiência e rota final ---------------------------------------
    def certificado(self) -> tuple[Optional[int], Optional[int]]:
        """(d_conhecido, d_otimista) do início ao alvo; (None, None) sem alvo.

        A busca otimista é limitada ao retângulo conhecido acrescido de uma
        borda de 1 célula: essa borda é toda desconhecida, então qualquer rota
        que saísse dela pode ser "projetada" sobre ela sem ficar mais longa.
        """
        alvo = self.mapa.alvo
        if alvo is None:
            return None, None
        d_conhecido = bfs(self.inicio, alvo, self.mapa.transitavel).custo
        lmin, lmax, cmin, cmax = self.mapa.limites()

        def otimista(celula: Celula) -> bool:
            return (lmin - 1 <= celula[0] <= lmax + 1 and cmin - 1 <= celula[1] <= cmax + 1
                    and self.mapa.valor(celula) != PAREDE)

        d_otimista = bfs(self.inicio, alvo, otimista).custo
        return d_conhecido, d_otimista

    def mapa_suficiente(self) -> bool:
        d_conhecido, d_otimista = self.certificado()
        return d_conhecido is not None and d_conhecido == d_otimista

    def rota(self) -> ResultadoBusca:
        """Rota ótima no mapa criado, com o mesmo A* da Parte 1."""
        if self.mapa.alvo is None:
            return ResultadoBusca('A*', None, 0, 0.0)
        return a_estrela(self.inicio, self.mapa.alvo, self.mapa.transitavel)
