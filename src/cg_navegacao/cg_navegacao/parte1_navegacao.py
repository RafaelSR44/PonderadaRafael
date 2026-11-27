"""Parte 1 — navegação com mapa.

    ros2 run cg_navegacao parte1 [--algoritmo astar|bfs|dijkstra] [--atraso 0.1]

1. Reinicia o labirinto e pede o mapa completo ao simulador (/get_map).
2. Modela o labirinto como grafo e calcula a rota ótima com A* (heurística de
   Manhattan). BFS e Dijkstra também rodam, para comparação: todos devem
   encontrar o mesmo custo mínimo.
3. Envia a rota ao robô pelo serviço /move_command, conferindo a posição
   devolvida a cada passo, até alcançar o alvo.
4. Salva a rota (JSON) e uma imagem (PNG) em resultados/<mapa>/.
"""

import argparse
import json
import time
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException

from .grade import (ALVO, ROBO, caminho_para_direcoes, encontrar, grade_para_texto,
                    resumir_direcoes, transitavel_em)
from .planejamento import ALGORITMOS
from .ros_interface import (ClienteCullingGames, EstadoInconsistente, analisar_argumentos,
                            executar_rota, pasta_resultados)

TENTATIVAS = 3


def _argumentos(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog='ros2 run cg_navegacao parte1',
        description='Parte 1: rota ótima usando o mapa completo e execução no simulador.')
    parser.add_argument('--algoritmo', choices=sorted(ALGORITMOS), default='astar',
                        help='algoritmo da rota executada (padrão: astar)')
    parser.add_argument('--atraso', type=float, default=0.1,
                        help='pausa entre movimentos, em segundos (padrão: 0.1)')
    parser.add_argument('--espera-reset', type=float, default=3.0,
                        help='tempo máximo aguardando o simulador aplicar o reset (padrão: 3)')
    parser.add_argument('--sem-reset', action='store_true',
                        help='não reinicia o labirinto: parte da posição atual do robô')
    parser.add_argument('--saida', default='resultados',
                        help='pasta dos resultados (padrão: ./resultados)')
    return analisar_argumentos(parser, argv)


def _tentativa(no: ClienteCullingGames, args: argparse.Namespace, espera_reset: float) -> dict:
    log = no.get_logger()
    nome_mapa = None
    if not args.sem_reset:
        nome_mapa = no.reiniciar_observando_mapa(timeout=espera_reset)
        log.info(f'Labirinto reiniciado: {nome_mapa}')

    grade = no.obter_mapa()
    inicio, alvo = encontrar(grade, ROBO), encontrar(grade, ALVO)
    if inicio is None or alvo is None:
        raise EstadoInconsistente('o mapa não tem robô e alvo (jogo já vencido?)')
    log.info(f'Mapa recebido via /get_map: {len(grade)}x{len(grade[0])} | '
             f'robô em {inicio} | alvo em {alvo}')

    # --- planejamento: os três algoritmos no mesmo grafo -------------------------
    transitavel = transitavel_em(grade)
    resultados = {nome: algoritmo(inicio, alvo, transitavel)
                  for nome, algoritmo in ALGORITMOS.items()}
    tabela = ['', f'{"algoritmo":<10} {"custo":>6} {"nós expandidos":>15} {"tempo (ms)":>11}']
    for resultado in resultados.values():
        custo = '-' if resultado.custo is None else resultado.custo
        tabela.append(f'{resultado.algoritmo:<10} {custo:>6} {resultado.nos_expandidos:>15} '
                      f'{resultado.tempo_ms:>11.2f}')
    log.info('Comparação dos algoritmos de busca:' + '\n'.join(tabela))

    escolhido = resultados[args.algoritmo]
    if not escolhido.encontrou:
        raise RuntimeError('Não existe caminho do robô até o alvo neste labirinto.')
    custos = {r.custo for r in resultados.values()}
    if len(custos) != 1:
        raise RuntimeError(f'Algoritmos divergiram no custo ótimo: {custos}')

    direcoes = caminho_para_direcoes(escolhido.caminho)
    log.info(f'Rota ótima ({escolhido.algoritmo}): {escolhido.custo} movimentos\n'
             f'{resumir_direcoes(direcoes)}\n\n'
             f'{grade_para_texto(grade, escolhido.caminho)}')

    # --- execução no simulador ------------------------------------------------------
    log.info('Executando a rota no simulador...')
    t0 = time.monotonic()
    ultima = executar_rota(no, direcoes, inicio, atraso=args.atraso)
    duracao = time.monotonic() - t0
    if not ultima.alvo_alcancado:
        raise EstadoInconsistente(f'a rota terminou em {ultima.posicao_robo}, mas o alvo '
                                  f'está em {ultima.posicao_alvo}')
    log.info(f'ALVO ALCANÇADO em {len(direcoes)} movimentos ({duracao:.1f} s).')

    # --- resultados -------------------------------------------------------------------
    pasta = pasta_resultados(args.saida, nome_mapa)
    resumo = {
        'parte': 1,
        'mapa': nome_mapa,
        'dimensoes': [len(grade), len(grade[0])],
        'inicio': list(inicio),
        'alvo': list(alvo),
        'algoritmo': args.algoritmo,
        'custo': escolhido.custo,
        'direcoes': direcoes,
        'caminho': [list(c) for c in escolhido.caminho],
        'comparacao': [{'algoritmo': r.algoritmo, 'custo': r.custo,
                        'nos_expandidos': r.nos_expandidos, 'tempo_ms': round(r.tempo_ms, 3)}
                       for r in resultados.values()],
        'execucao': {'movimentos': len(direcoes), 'posicao_final': list(ultima.posicao_robo),
                     'alvo_alcancado': True, 'duracao_s': round(duracao, 2)},
    }
    (pasta / 'parte1_rota.json').write_text(json.dumps(resumo, indent=2, ensure_ascii=False))
    try:
        from .visualizacao import salvar_png
        salvar_png(pasta / 'parte1_rota.png', grade, rota=escolhido.caminho,
                   titulo=f'Parte 1 - {nome_mapa or "mapa"}: rota ótima ({escolhido.algoritmo}) '
                          f'= {escolhido.custo} movimentos')
    except Exception as erro:  # a imagem é opcional
        log.warning(f'Não foi possível salvar a imagem: {erro}')
    log.info(f'Resultados salvos em {pasta}/')
    return resumo


def executar(no: ClienteCullingGames, args: argparse.Namespace) -> dict:
    no.aguardar_servicos(usar_mapa=True)
    for tentativa in range(1, TENTATIVAS + 1):
        try:
            return _tentativa(no, args, espera_reset=args.espera_reset * tentativa)
        except EstadoInconsistente as erro:
            if args.sem_reset or tentativa == TENTATIVAS:
                raise RuntimeError(f'Estado inesperado do simulador: {erro}') from erro
            no.get_logger().warning(
                f'Estado do simulador mudou durante a execução ({erro}); reiniciando e '
                f'tentando de novo ({tentativa + 1}/{TENTATIVAS})...')


def main(argv: Optional[list[str]] = None) -> None:
    rclpy.init(args=argv)
    args = _argumentos(argv)
    no = ClienteCullingGames('parte1_navegacao')
    try:
        executar(no, args)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as erro:
        no.get_logger().error(str(erro))
        raise SystemExit(1)
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
