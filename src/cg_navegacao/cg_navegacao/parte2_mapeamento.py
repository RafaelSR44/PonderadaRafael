"""Parte 2 — mapeamento do labirinto.

    ros2 run cg_navegacao parte2 [--parar-quando-suficiente] [--sem-janela]

Fase 1  Exploração: o robô percorre o labirinto usando SOMENTE os sensores
        (/culling_games/robot_sensors) e o /move_command, construindo o mapa
        por exploração de fronteiras (ver exploracao.py). /get_map não é usado.
Fase 2  Planejamento: rota ótima no mapa criado, com o mesmo A* da Parte 1.
Fase 3  Comprovação de que o mapa criado é suficiente:
          a) certificado: a menor rota por células conhecidas é igual ao limite
             inferior otimista -> a rota é ótima também no labirinto real;
          b) validação: compara mapa e rota com o mapa real (/get_map, consultado
             só aqui, depois do mapeamento) e com o resultado salvo da Parte 1.
Fase 4  Reprodução: o robô volta ao ponto de partida guiado pelo mapa criado e
        executa a rota até o alvo. Como o alvo nunca é tocado na exploração, o
        labirinto fica no mesmo estado do início da Parte 1 (equivale a um reset).
"""

import argparse
import json
import os
import time
from collections import deque
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException

from .exploracao import Explorador
from .grade import (ALVO, DESCONHECIDO, LIVRE, PAREDE, ROBO, Celula, Grade,
                    caminho_para_direcoes, encontrar, grade_para_texto, resumir_direcoes,
                    somar, transitavel_em, vizinhos4)
from .planejamento import a_estrela, bfs
from .ros_interface import (ClienteCullingGames, EstadoInconsistente, analisar_argumentos,
                            executar_rota, pasta_resultados)
from .simulacao import salvar_csv

TENTATIVAS = 3


def _argumentos(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog='ros2 run cg_navegacao parte2',
        description='Parte 2: mapeia o labirinto só com os sensores e comprova que o mapa '
                    'criado reproduz a rota da Parte 1.')
    parser.add_argument('--parar-quando-suficiente', action='store_true',
                        help='encerra a exploração assim que o mapa já garante a rota ótima, '
                             'em vez de mapear todo o labirinto')
    parser.add_argument('--atraso-exploracao', type=float, default=0.0,
                        help='pausa extra entre passos da exploração, em s (padrão: 0)')
    parser.add_argument('--atraso-rota', type=float, default=0.1,
                        help='pausa entre movimentos ao reproduzir a rota (padrão: 0.1)')
    parser.add_argument('--assentamento', type=float, default=0.03,
                        help='tempo para descartar leituras antigas dos sensores após cada '
                             'passo, em s (padrão: 0.03)')
    parser.add_argument('--espera-reset', type=float, default=3.0,
                        help='tempo máximo aguardando o simulador aplicar o reset (padrão: 3)')
    parser.add_argument('--sem-validacao', action='store_true',
                        help='não consulta /get_map nem mesmo para validar o resultado')
    parser.add_argument('--sem-janela', action='store_true',
                        help='não abre a janela com o mapa sendo construído')
    parser.add_argument('--sem-reset', action='store_true',
                        help='não reinicia o labirinto antes de explorar')
    parser.add_argument('--saida', default='resultados',
                        help='pasta dos resultados (padrão: ./resultados)')
    return analisar_argumentos(parser, argv)


# --- janela ao vivo (opcional) ---------------------------------------------------------
def _abrir_janela(args: argparse.Namespace, log):
    if args.sem_janela:
        return None
    if not any(os.environ.get(v) for v in ('DISPLAY', 'WAYLAND_DISPLAY', 'SDL_VIDEODRIVER')):
        log.info('Sem display gráfico: janela do mapa desativada.')
        return None
    try:
        from .visualizacao import JanelaMapa
        return JanelaMapa()
    except Exception as erro:
        log.warning(f'Não foi possível abrir a janela do mapa: {erro}')
        return None


def _desenhar(janela, explorador: Explorador, titulo: str, rota=(), robo=None) -> None:
    if janela is None or not janela.aberta:
        return
    grade, origem = explorador.mapa.para_grade()
    janela.atualizar(grade, origem=origem, titulo=titulo, visitadas=explorador.trajeto,
                     fronteiras=() if rota else explorador.fronteiras(), rota=rota,
                     inicio=explorador.inicio,
                     robo=explorador.posicao if robo is None else robo)


# --- fase 1: exploração ------------------------------------------------------------------
def _ler_sensores_confiavel(no: ClienteCullingGames, explorador: Explorador,
                            assentamento: float, tentativas: int = 20) -> dict:
    """Leitura atual dos sensores, conferida com o mapa já construído."""
    for _ in range(tentativas):
        leitura = no.ler_sensores(assentamento=assentamento)
        if explorador.leitura_consistente(leitura):
            return leitura
    raise EstadoInconsistente('leituras dos sensores incompatíveis com o mapa construído')


def _explorar(no: ClienteCullingGames, args: argparse.Namespace, janela, log):
    explorador = Explorador(parar_quando_suficiente=args.parar_quando_suficiente)
    deslocamento: Optional[Celula] = None  # posição absoluta - posição relativa
    avisou_alvo = avisou_suficiente = False
    t0 = time.monotonic()
    while True:
        explorador.registrar_leitura(_ler_sensores_confiavel(no, explorador, args.assentamento))
        if explorador.mapa.alvo is not None and not avisou_alvo:
            avisou_alvo = True
            log.info(f'Passo {explorador.passos}: alvo avistado pelos sensores '
                     f'(posição relativa ao início: {explorador.mapa.alvo}).')
        if explorador.passo_mapa_suficiente is not None and not avisou_suficiente:
            avisou_suficiente = True
            d_conhecido, _ = explorador.certificado()
            log.info(f'Passo {explorador.passos}: o mapa parcial já garante a rota ótima '
                     f'({d_conhecido} movimentos): d_conhecido = d_otimista.')
        _desenhar(janela, explorador, f'Exploração - passo {explorador.passos} | '
                                      f'{len(explorador.mapa.celulas)} células conhecidas')

        direcao = explorador.proximo_movimento()
        if direcao is None:
            break
        if args.atraso_exploracao > 0:
            no.esperar(args.atraso_exploracao)
        resposta = no.mover(direcao)
        if not resposta.sucesso:
            raise EstadoInconsistente(f'movimento {direcao} recusado na posição relativa '
                                      f'{explorador.posicao}')
        explorador.confirmar_movimento(direcao)
        # Localização: a odometria (posição relativa) é conferida com a posição
        # devolvida pelo /move_command. O campo target_pos NÃO é usado.
        relativo = explorador.posicao
        if deslocamento is None:
            deslocamento = (resposta.posicao_robo[0] - relativo[0],
                            resposta.posicao_robo[1] - relativo[1])
        elif somar(relativo, deslocamento) != resposta.posicao_robo:
            raise EstadoInconsistente('a odometria divergiu da posição informada pelo '
                                      'simulador')
        if explorador.passos % 100 == 0:
            log.info(f'... passo {explorador.passos}: {len(explorador.mapa.celulas)} células '
                     f'conhecidas, {len(explorador.fronteiras())} fronteiras abertas')
    return explorador, deslocamento, time.monotonic() - t0


def _grade_formato_simulador(explorador: Explorador) -> Grade:
    """Mapa criado no formato CSV do simulador (desconhecido vira parede)."""
    grade, origem = explorador.mapa.para_grade()
    saida = [[PAREDE if valor == DESCONHECIDO else valor for valor in linha] for linha in grade]
    saida[explorador.inicio[0] - origem[0]][explorador.inicio[1] - origem[1]] = ROBO
    return saida


# --- fase 3b: validação com o mapa real ---------------------------------------------------
def _validar(no: ClienteCullingGames, explorador: Explorador, deslocamento: Optional[Celula],
             direcoes: list[str], pasta: Path):
    real = no.obter_mapa()
    if deslocamento is None:  # o robô não se moveu: o 'r' do mapa real é o início
        deslocamento = encontrar(real, ROBO)
    inicio_abs = somar(explorador.inicio, deslocamento)
    alvo_abs = somar(explorador.mapa.alvo, deslocamento)
    transitavel_real = transitavel_em(real)

    # (1) Cada célula do mapa criado confere com o mapa real?
    divergencias = 0
    for (i, j), valor in explorador.mapa.celulas.items():
        ai, aj = i + deslocamento[0], j + deslocamento[1]
        valor_real = real[ai][aj] if 0 <= ai < len(real) and 0 <= aj < len(real[ai]) else None
        if valor_real == ROBO:
            valor_real = LIVRE
        divergencias += valor != valor_real

    # (2) Alguma célula livre alcançável (sem atravessar o alvo) ficou sem mapear?
    nao_mapeadas = 0
    vistos = {inicio_abs}
    fila = deque([inicio_abs])
    while fila:
        atual = fila.popleft()
        relativo = (atual[0] - deslocamento[0], atual[1] - deslocamento[1])
        nao_mapeadas += explorador.mapa.valor(relativo) != LIVRE
        for _, vizinho in vizinhos4(atual):
            if (vizinho not in vistos and transitavel_real(vizinho)
                    and real[vizinho[0]][vizinho[1]] != ALVO):
                vistos.add(vizinho)
                fila.append(vizinho)

    # (3) Rota da Parte 1 = A* no mapa real
    referencia = a_estrela(inicio_abs, alvo_abs, transitavel_real)
    direcoes_ref = caminho_para_direcoes(referencia.caminho) if referencia.encontrou else None
    validacao = {
        'celulas_comparadas': len(explorador.mapa.celulas),
        'divergencias': divergencias,
        'celulas_livres_alcancaveis_nao_mapeadas': nao_mapeadas,
        'inicio_absoluto': list(inicio_abs),
        'alvo_absoluto': list(alvo_abs),
        'custo_rota_parte1': referencia.custo,
        'rota_identica_a_parte1': direcoes == direcoes_ref,
        'mesmo_custo_da_parte1': referencia.custo == len(direcoes),
        'parte1_json': None,
    }
    arquivo_parte1 = pasta / 'parte1_rota.json'
    if arquivo_parte1.exists():
        parte1 = json.loads(arquivo_parte1.read_text())
        validacao['parte1_json'] = {
            'arquivo': str(arquivo_parte1),
            'custo': parte1.get('custo'),
            'rota_identica': parte1.get('direcoes') == direcoes,
        }
    return validacao, deslocamento


# --- programa principal -----------------------------------------------------------------
def executar(no: ClienteCullingGames, args: argparse.Namespace) -> dict:
    log = no.get_logger()
    no.aguardar_servicos(usar_mapa=not args.sem_validacao)
    janela = _abrir_janela(args, log)

    # Fase 1 ---------------------------------------------------------------------------
    modo = 'até o mapa ser suficiente' if args.parar_quando_suficiente else 'mapeamento completo'
    nome_mapa = None
    for tentativa in range(1, TENTATIVAS + 1):
        if not args.sem_reset:
            nome_mapa = no.reiniciar_observando_sensores(
                timeout=args.espera_reset * tentativa, assentamento=args.assentamento)
            log.info(f'Labirinto reiniciado: {nome_mapa}')
        log.info(f'FASE 1 - exploração ({modo}) usando apenas sensores e /move_command...')
        try:
            explorador, deslocamento, duracao_exploracao = _explorar(no, args, janela, log)
            break
        except EstadoInconsistente as erro:
            if args.sem_reset or tentativa == TENTATIVAS:
                raise RuntimeError(f'Estado inesperado do simulador: {erro}') from erro
            log.warning(f'Estado do simulador mudou durante a exploração ({erro}); '
                        f'reiniciando e tentando de novo ({tentativa + 1}/{TENTATIVAS})...')
    pasta = pasta_resultados(args.saida, nome_mapa)
    grade_criada, origem = explorador.mapa.para_grade()
    desconhecidas = sum(linha.count(DESCONHECIDO) for linha in grade_criada)
    log.info(f'Exploração concluída: {explorador.passos} passos em {duracao_exploracao:.1f} s, '
             f'{len(explorador.mapa.celulas)} células mapeadas '
             f'(mapa {len(grade_criada)}x{len(grade_criada[0])}, '
             f'{desconhecidas} células nunca observadas).')
    salvar_csv(pasta / 'parte2_mapa_criado.csv', _grade_formato_simulador(explorador))

    # Fase 2 ---------------------------------------------------------------------------
    rota = explorador.rota()
    if not rota.encontrou:
        raise RuntimeError('O alvo não foi encontrado ou não é alcançável no mapa criado. '
                           f'Mapa salvo em {pasta}/parte2_mapa_criado.csv')
    direcoes = caminho_para_direcoes(rota.caminho)
    log.info(f'FASE 2 - rota no mapa criado (A*): {rota.custo} movimentos\n'
             f'{resumir_direcoes(direcoes)}\n\n'
             f'{grade_para_texto(grade_criada, rota.caminho, origem)}')

    # Fase 3 ---------------------------------------------------------------------------
    d_conhecido, d_otimista = explorador.certificado()
    validacao = None
    if not args.sem_validacao:
        validacao, deslocamento = _validar(no, explorador, deslocamento, direcoes, pasta)

    # Fase 4 ---------------------------------------------------------------------------
    # O robô volta ao ponto de partida guiado pelo mapa criado (BFS, sem passar
    # pelo alvo). Nada no labirinto mudou além da posição do robô, então o estado
    # fica idêntico ao início da Parte 1 — sem depender do reset assíncrono.
    def absoluta(relativa: Celula) -> Optional[Celula]:
        return somar(relativa, deslocamento) if deslocamento is not None else None

    volta = bfs(explorador.posicao, explorador.inicio, explorador.mapa.livre)
    direcoes_volta = caminho_para_direcoes(volta.caminho)
    if direcoes_volta:
        log.info(f'FASE 4 - voltando ao ponto de partida pelo mapa criado '
                 f'({len(direcoes_volta)} movimentos)...')
        executar_rota(no, direcoes_volta, absoluta(explorador.posicao),
                      atraso=args.atraso_exploracao,
                      ao_mover=lambda passo, _r: _desenhar(
                          janela, explorador, f'Voltando ao início - passo {passo}',
                          robo=volta.caminho[passo]))
    log.info(f'FASE 4 - reproduzindo a rota do mapa criado ({len(direcoes)} movimentos)...')

    def ao_mover(passo, _resposta):
        _desenhar(janela, explorador, f'Reproduzindo a rota - passo {passo}/{len(direcoes)}',
                  rota=rota.caminho, robo=rota.caminho[passo])

    t0 = time.monotonic()
    ultima = executar_rota(no, direcoes, absoluta(explorador.inicio), atraso=args.atraso_rota,
                           ao_mover=ao_mover)
    duracao_rota = time.monotonic() - t0

    # Relatório ------------------------------------------------------------------------
    linhas = ['', '=' * 66, 'COMPROVAÇÃO - o mapa criado é suficiente para a rota da Parte 1',
              '=' * 66,
              f'Exploração: {explorador.passos} passos; mapa ficou suficiente no passo '
              f'{explorador.passo_mapa_suficiente}',
              f'Rota no mapa criado (A*): {rota.custo} movimentos',
              f'Certificado: d_conhecido = {d_conhecido}, d_otimista = {d_otimista} -> '
              + ('rota ÓTIMA garantida pelo próprio mapa' if d_conhecido == d_otimista
                 else 'sem garantia')]
    if validacao is not None:
        linhas += [
            f'Validação com o mapa real (/get_map, só após o mapeamento): '
            f'{validacao["divergencias"]} divergências em {validacao["celulas_comparadas"]} '
            f'células; {validacao["celulas_livres_alcancaveis_nao_mapeadas"]} células livres '
            'alcançáveis sem mapear',
            f'Rota da Parte 1 (A* no mapa real): {validacao["custo_rota_parte1"]} movimentos | '
            f'mesma rota: {"SIM" if validacao["rota_identica_a_parte1"] else "NÃO"}']
        if validacao['parte1_json']:
            linhas.append(f'Comparação com {validacao["parte1_json"]["arquivo"]}: mesma rota: '
                          f'{"SIM" if validacao["parte1_json"]["rota_identica"] else "NÃO"}')
    linhas += ['Reprodução no simulador: '
               + (f'ALVO ALCANÇADO em {len(direcoes)} movimentos' if ultima.alvo_alcancado
                  else f'falhou (robô em {ultima.posicao_robo})'), '=' * 66]
    log.info('\n'.join(linhas))

    resumo = {
        'parte': 2,
        'mapa': nome_mapa,
        'modo': 'suficiente' if args.parar_quando_suficiente else 'completo',
        'exploracao': {
            'passos': explorador.passos,
            'duracao_s': round(duracao_exploracao, 2),
            'celulas_mapeadas': len(explorador.mapa.celulas),
            'celulas_nunca_observadas': desconhecidas,
            'dimensoes_mapa_criado': [len(grade_criada), len(grade_criada[0])],
            'passo_alvo_avistado': explorador.passo_alvo_avistado,
            'passo_mapa_suficiente': explorador.passo_mapa_suficiente,
            'trajeto_relativo': [list(c) for c in explorador.trajeto],
        },
        'rota_mapa_criado': {'algoritmo': 'A*', 'custo': rota.custo, 'direcoes': direcoes,
                             'nos_expandidos': rota.nos_expandidos},
        'certificado': {'d_conhecido': d_conhecido, 'd_otimista': d_otimista,
                        'rota_otima_garantida': d_conhecido == d_otimista},
        'validacao': validacao,
        'reproducao': {'movimentos_volta_ao_inicio': len(direcoes_volta),
                       'movimentos': len(direcoes), 'alvo_alcancado': ultima.alvo_alcancado,
                       'posicao_final': list(ultima.posicao_robo),
                       'duracao_s': round(duracao_rota, 2)},
    }
    (pasta / 'parte2_resultado.json').write_text(json.dumps(resumo, indent=2, ensure_ascii=False))
    try:
        from .visualizacao import salvar_png
        salvar_png(pasta / 'parte2_mapa_criado.png', grade_criada, origem=origem,
                   visitadas=explorador.trajeto, rota=rota.caminho, inicio=explorador.inicio,
                   titulo=f'Parte 2 - mapa criado ({explorador.passos} passos de exploração) | '
                          f'rota = {rota.custo} movimentos')
    except Exception as erro:  # a imagem é opcional
        log.warning(f'Não foi possível salvar a imagem: {erro}')
    log.info(f'Resultados salvos em {pasta}/')

    if janela is not None:
        janela.manter_aberta(3.0)
        janela.fechar()
    if not ultima.alvo_alcancado:
        raise RuntimeError('A rota do mapa criado não levou o robô ao alvo')
    return resumo


def main(argv: Optional[list[str]] = None) -> None:
    rclpy.init(args=argv)
    args = _argumentos(argv)
    no = ClienteCullingGames('parte2_mapeamento')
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
