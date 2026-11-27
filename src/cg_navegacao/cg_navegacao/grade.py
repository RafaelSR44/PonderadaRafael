"""Representação do labirinto como um grafo em grade (grid).

O labirinto é uma matriz de células. Cada célula (linha, coluna) é um vértice
do grafo e existe uma aresta, de custo 1, entre duas células vizinhas na
horizontal ou na vertical quando ambas são transitáveis — exatamente os
movimentos que o robô consegue fazer (cima, baixo, esquerda, direita).

Valores usados pelo simulador em cada célula:
    'b' -> bloqueado (parede, PRETO)
    'f' -> livre (BRANCO)
    'r' -> robô (AZUL)
    't' -> alvo (VERMELHO)
"""

from typing import Callable, Iterable, Iterator, Optional, Sequence

Celula = tuple[int, int]
Grade = list[list[str]]

PAREDE = 'b'
LIVRE = 'f'
ROBO = 'r'
ALVO = 't'
DESCONHECIDO = '?'  # usado apenas no mapa construído pelo robô (Parte 2)

# Movimentos do robô (nomes aceitos pelo serviço /move_command) e o
# deslocamento (linha, coluna) de cada um. A ordem é fixa para que as buscas
# sejam determinísticas (mesmo critério de desempate em todas as execuções).
DIRECOES: dict[str, Celula] = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
}

# Campos da mensagem cg_interfaces/msg/RobotSensors e a célula que cada um
# observa, relativa à posição do robô.
SENSORES: dict[str, Celula] = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
    'up_left': (-1, -1),
    'up_right': (-1, 1),
    'down_left': (1, -1),
    'down_right': (1, 1),
}


def somar(celula: Celula, delta: Celula) -> Celula:
    """Desloca uma célula: (l, c) + (dl, dc)."""
    return (celula[0] + delta[0], celula[1] + delta[1])


def vizinhos4(celula: Celula) -> Iterator[tuple[str, Celula]]:
    """Vizinhos ortogonais de uma célula (arestas do grafo), em ordem fixa."""
    for direcao, delta in DIRECOES.items():
        yield direcao, somar(celula, delta)


def manhattan(a: Celula, b: Celula) -> int:
    """Distância de Manhattan: |Δlinha| + |Δcoluna|."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def direcao_entre(origem: Celula, destino: Celula) -> str:
    """Nome do movimento que leva de `origem` até a vizinha `destino`."""
    delta = (destino[0] - origem[0], destino[1] - origem[1])
    for direcao, deslocamento in DIRECOES.items():
        if deslocamento == delta:
            return direcao
    raise ValueError(f'{origem} e {destino} não são células vizinhas')


def caminho_para_direcoes(caminho: Sequence[Celula]) -> list[str]:
    """Converte uma sequência de células em comandos ('up', 'down', ...)."""
    return [direcao_entre(a, b) for a, b in zip(caminho, caminho[1:])]


def direcoes_para_caminho(inicio: Celula, direcoes: Iterable[str]) -> list[Celula]:
    """Converte comandos de movimento na sequência de células visitadas."""
    caminho = [inicio]
    for direcao in direcoes:
        caminho.append(somar(caminho[-1], DIRECOES[direcao]))
    return caminho


def resumir_direcoes(direcoes: Sequence[str]) -> str:
    """Forma compacta de uma rota, ex.: 'down x4, right x2, up x1'."""
    blocos: list[list] = []
    for direcao in direcoes:
        if blocos and blocos[-1][0] == direcao:
            blocos[-1][1] += 1
        else:
            blocos.append([direcao, 1])
    return ', '.join(f'{direcao} x{quantidade}' for direcao, quantidade in blocos)


def desachatar(achatada: Sequence[str], forma: Sequence[int]) -> Grade:
    """Reconstrói a matriz a partir da resposta do serviço /get_map."""
    linhas, colunas = int(forma[0]), int(forma[1])
    if len(achatada) != linhas * colunas:
        raise ValueError(
            f'Mapa inválido: {len(achatada)} células para a forma {linhas}x{colunas}')
    return [list(achatada[i * colunas:(i + 1) * colunas]) for i in range(linhas)]


def encontrar(grade: Grade, valor: str) -> Optional[Celula]:
    """Primeira célula da grade com o valor dado (ou None)."""
    for i, linha in enumerate(grade):
        for j, celula in enumerate(linha):
            if celula == valor:
                return (i, j)
    return None


def transitavel_em(grade: Grade) -> Callable[[Celula], bool]:
    """Predicado 'o robô pode ocupar esta célula?' para um mapa completo."""
    def transitavel(celula: Celula) -> bool:
        i, j = celula
        return 0 <= i < len(grade) and 0 <= j < len(grade[i]) and grade[i][j] != PAREDE
    return transitavel


def grade_para_texto(grade: Grade, rota: Iterable[Celula] = (),
                     origem: Celula = (0, 0)) -> str:
    """Desenho em texto: '#' parede, '.' livre, 'R' robô, 'T' alvo,
    '*' rota e '?' desconhecido. `origem` é a coordenada de grade[0][0]."""
    simbolos = {PAREDE: '#', LIVRE: '.', ROBO: 'R', ALVO: 'T', DESCONHECIDO: '?'}
    linhas = [[simbolos.get(valor, '?') for valor in linha] for linha in grade]
    for (i, j) in rota:
        li, lj = i - origem[0], j - origem[1]
        if 0 <= li < len(linhas) and 0 <= lj < len(linhas[li]) and linhas[li][lj] == '.':
            linhas[li][lj] = '*'
    return '\n'.join(''.join(linha) for linha in linhas)
