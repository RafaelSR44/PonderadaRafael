"""Desenho dos mapas com pygame.

- `salvar_png`: imagens dos resultados (não precisa de tela).
- `JanelaMapa`: janela que mostra, ao vivo, o mapa sendo construído na Parte 2.
"""

import os
import time
import warnings
from pathlib import Path
from typing import Iterable, Optional

os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')
warnings.filterwarnings('ignore', message='Your system is avx2 capable', category=RuntimeWarning)
import pygame  # noqa: E402

from .grade import ALVO, DESCONHECIDO, LIVRE, PAREDE, ROBO, Celula, Grade  # noqa: E402

# Mesmas cores do simulador (cg/Maze.py) + cores das camadas extras
CORES = {
    PAREDE: (35, 38, 52),
    LIVRE: (220, 224, 232),
    ROBO: (114, 135, 253),
    ALVO: (230, 69, 83),
    DESCONHECIDO: (98, 102, 120),
}
COR_LINHAS = (0, 0, 0)
COR_VISITADA = (183, 198, 242)
COR_FRONTEIRA = (250, 179, 135)
COR_ROTA = (46, 160, 67)
COR_FUNDO = (24, 26, 36)
COR_TEXTO = (235, 236, 242)
ALTURA_TITULO = 34


def _fonte(tamanho: int):
    try:
        if not pygame.font.get_init():
            pygame.font.init()
        return pygame.font.Font(None, tamanho)
    except Exception:  # fonte indisponível: desenha sem texto
        return None


def desenhar_mapa(superficie: pygame.Surface, grade: Grade, *, origem: Celula = (0, 0),
                  titulo: str = '', rota: Iterable[Celula] = (),
                  visitadas: Iterable[Celula] = (), fronteiras: Iterable[Celula] = (),
                  inicio: Optional[Celula] = None, robo: Optional[Celula] = None) -> None:
    """Desenha a grade; as células extras usam o mesmo sistema de `origem`."""
    largura, altura = superficie.get_size()
    superficie.fill(COR_FUNDO)
    topo = ALTURA_TITULO if titulo else 0
    linhas = len(grade)
    colunas = max(len(linha) for linha in grade)
    lado = max(1, min(largura // colunas, (altura - topo) // linhas))
    x0 = (largura - lado * colunas) // 2
    y0 = topo + (altura - topo - lado * linhas) // 2

    def indice(celula: Celula) -> tuple[int, int]:
        return celula[0] - origem[0], celula[1] - origem[1]

    def retangulo(celula: Celula, margem: int = 0) -> pygame.Rect:
        i, j = indice(celula)
        return pygame.Rect(x0 + j * lado + margem, y0 + i * lado + margem,
                           lado - 2 * margem, lado - 2 * margem)

    def valor(celula: Celula) -> str:
        i, j = indice(celula)
        if 0 <= i < linhas and 0 <= j < len(grade[i]):
            return grade[i][j]
        return DESCONHECIDO

    for i, linha in enumerate(grade):
        for j, celula in enumerate(linha):
            pygame.draw.rect(superficie, CORES.get(celula, CORES[DESCONHECIDO]),
                             pygame.Rect(x0 + j * lado, y0 + i * lado, lado, lado))
    for celula in set(visitadas):
        if valor(celula) == LIVRE:
            pygame.draw.rect(superficie, COR_VISITADA, retangulo(celula))
    for celula in fronteiras:
        pygame.draw.rect(superficie, COR_FRONTEIRA, retangulo(celula))
    rota = list(rota)
    if len(rota) >= 2:
        pontos = [retangulo(celula).center for celula in rota]
        pygame.draw.lines(superficie, COR_ROTA, False, pontos, max(2, lado // 3))
    if inicio is not None:
        pygame.draw.rect(superficie, CORES[ROBO], retangulo(inicio, max(1, lado // 5)))
    if robo is not None:
        pygame.draw.rect(superficie, CORES[ROBO], retangulo(robo))

    for j in range(colunas + 1):
        x = x0 + j * lado
        pygame.draw.line(superficie, COR_LINHAS, (x, y0), (x, y0 + linhas * lado))
    for i in range(linhas + 1):
        y = y0 + i * lado
        pygame.draw.line(superficie, COR_LINHAS, (x0, y), (x0 + colunas * lado, y))

    fonte = _fonte(24) if titulo else None
    if fonte is not None:
        superficie.blit(fonte.render(titulo, True, COR_TEXTO), (10, 9))


def salvar_png(caminho: Path, grade: Grade, lado: int = 720, **opcoes) -> None:
    """Renderiza o mapa em memória e salva como PNG."""
    altura = lado + (ALTURA_TITULO if opcoes.get('titulo') else 0)
    superficie = pygame.Surface((lado, altura))
    desenhar_mapa(superficie, grade, **opcoes)
    pygame.image.save(superficie, str(caminho))


class JanelaMapa:
    """Janela pygame com o mapa parcial do robô (atualizada a cada passo)."""

    def __init__(self, titulo: str = 'Parte 2 - mapa construido pelo robo',
                 lado: int = 640) -> None:
        pygame.display.init()
        self._tela = pygame.display.set_mode((lado, lado + ALTURA_TITULO))
        pygame.display.set_caption(titulo)
        self.aberta = True

    def _processar_eventos(self) -> None:
        for evento in pygame.event.get():
            if evento.type == pygame.QUIT:
                self.fechar()
                return

    def atualizar(self, grade: Grade, **opcoes) -> None:
        if not self.aberta:
            return
        self._processar_eventos()
        if self.aberta:
            desenhar_mapa(self._tela, grade, **opcoes)
            pygame.display.flip()

    def manter_aberta(self, segundos: float) -> None:
        prazo = time.monotonic() + segundos
        while self.aberta and time.monotonic() < prazo:
            self._processar_eventos()
            time.sleep(0.05)

    def fechar(self) -> None:
        if self.aberta:
            self.aberta = False
            pygame.display.quit()
