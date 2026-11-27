"""Réplica mínima das regras do simulador, sem ROS e sem pygame.

Reproduz Robot.move() e Robot.check_surroundings() do pacote `cg` para testar
os algoritmos (testes automáticos e avaliação offline em todos os mapas).
"""

import csv
from pathlib import Path

from .exploracao import Explorador
from .grade import ALVO, DIRECOES, LIVRE, PAREDE, ROBO, SENSORES, Grade, encontrar, somar


def carregar_csv(caminho: str | Path) -> Grade:
    """Lê um mapa no formato do simulador (CSV com b/f/r/t)."""
    with open(caminho, newline='') as arquivo:
        return [linha for linha in csv.reader(arquivo) if linha]


def salvar_csv(caminho: str | Path, grade: Grade) -> None:
    """Grava um mapa no formato do simulador."""
    with open(caminho, 'w', newline='') as arquivo:
        csv.writer(arquivo, lineterminator='\n').writerows(grade)


class RoboSimulado:
    """Robô com as mesmas regras do simulador: 4 movimentos e 8 sensores."""

    def __init__(self, grade: Grade) -> None:
        self.grade = [list(linha) for linha in grade]
        self.posicao = encontrar(self.grade, ROBO)
        self.alvo = encontrar(self.grade, ALVO)
        if self.posicao is None or self.alvo is None:
            raise ValueError('O mapa precisa ter um robô (r) e um alvo (t)')
        self.venceu = False
        self.movimentos = 0

    def sensores(self) -> dict[str, str]:
        return {campo: self.grade[i][j]
                for campo, (i, j) in ((campo, somar(self.posicao, delta))
                                      for campo, delta in SENSORES.items())}

    def mover(self, direcao: str) -> bool:
        if self.venceu:
            return False  # o simulador ignora comandos após a vitória
        destino = somar(self.posicao, DIRECOES[direcao])
        if self.grade[destino[0]][destino[1]] == PAREDE:
            return False
        self.grade[self.posicao[0]][self.posicao[1]] = LIVRE
        self.grade[destino[0]][destino[1]] = ROBO
        self.posicao = destino
        self.movimentos += 1
        if destino == self.alvo:
            self.venceu = True
        return True


def explorar(robo: RoboSimulado, parar_quando_suficiente: bool = False,
             limite_passos: int = 100_000) -> Explorador:
    """Executa a exploração da Parte 2 com o robô simulado."""
    explorador = Explorador(parar_quando_suficiente=parar_quando_suficiente)
    for _ in range(limite_passos):
        explorador.registrar_leitura(robo.sensores())
        direcao = explorador.proximo_movimento()
        if direcao is None:
            return explorador
        if not robo.mover(direcao):
            raise RuntimeError(f'Movimento inesperadamente bloqueado: {direcao}')
        explorador.confirmar_movimento(direcao)
    raise RuntimeError('Limite de passos excedido na exploração')
