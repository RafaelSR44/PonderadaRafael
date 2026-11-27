"""Comunicação com o simulador Culling Games via ROS 2.

Serviços:
  /move_command (cg_interfaces/srv/MoveCmd) -> move o robô uma célula
  /get_map      (cg_interfaces/srv/GetMap)  -> mapa completo (Parte 1 e validação)
  /reset        (cg_interfaces/srv/Reset)   -> reinicia o labirinto atual
Tópico:
  /culling_games/robot_sensors (cg_interfaces/msg/RobotSensors) -> 8 vizinhos
"""

import argparse
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Sequence

import rclpy
from cg_interfaces.msg import RobotSensors
from cg_interfaces.srv import GetMap, MoveCmd, Reset
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

from .grade import DIRECOES, SENSORES, Celula, Grade, desachatar, somar

TOPICO_SENSORES = '/culling_games/robot_sensors'
MARGEM_RESET = 0.2  # s extras após detectar o reset (o simulador troca mapa e robô)


class EstadoInconsistente(RuntimeError):
    """O simulador não está no estado esperado (ex.: reset aplicado com atraso)."""


@dataclass
class RespostaMovimento:
    sucesso: bool
    posicao_robo: Celula
    posicao_alvo: Celula

    @property
    def alvo_alcancado(self) -> bool:
        """O simulador informa a posição do alvo antes do movimento; se o robô
        terminou nela, o jogo foi vencido."""
        return self.posicao_robo == self.posicao_alvo


def _celula(vetor) -> Celula:
    return (int(vetor[0]), int(vetor[1]))


class ClienteCullingGames(Node):
    """Nó ROS 2 com clientes dos serviços e assinante dos sensores do robô."""

    def __init__(self, nome_no: str) -> None:
        super().__init__(nome_no)
        self._cli_mover = self.create_client(MoveCmd, '/move_command')
        self._cli_mapa = self.create_client(GetMap, '/get_map')
        self._cli_reset = self.create_client(Reset, '/reset')
        # O simulador publica com QoS "sensor data" (best effort): o assinante
        # precisa usar o mesmo perfil para ser compatível.
        self.create_subscription(RobotSensors, TOPICO_SENSORES, self._ao_receber_sensores,
                                 qos_profile_sensor_data)
        self._leitura: Optional[dict[str, str]] = None
        self._instante_leitura = 0.0

    # --- infraestrutura ---------------------------------------------------------
    def _ao_receber_sensores(self, msg: RobotSensors) -> None:
        self._leitura = {campo: getattr(msg, campo) for campo in SENSORES}
        self._instante_leitura = time.monotonic()

    def esperar(self, segundos: float) -> None:
        """Pausa sem bloquear o ROS (continua processando as mensagens)."""
        prazo = time.monotonic() + segundos
        while (restante := prazo - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=min(0.05, restante))

    def aguardar_servicos(self, usar_mapa: bool, timeout: float = 60.0) -> None:
        servicos = [('/move_command', self._cli_mover), ('/reset', self._cli_reset)]
        if usar_mapa:
            servicos.append(('/get_map', self._cli_mapa))
        prazo = time.monotonic() + timeout
        for nome, cliente in servicos:
            while not cliente.wait_for_service(timeout_sec=1.0):
                if time.monotonic() > prazo:
                    raise TimeoutError(
                        f'Serviço {nome} indisponível. O simulador está rodando? '
                        '(ros2 run cg maze)')
                self.get_logger().info(f'Aguardando o serviço {nome}...')

    def _chamar(self, cliente, requisicao, timeout: float = 10.0):
        futuro = cliente.call_async(requisicao)
        rclpy.spin_until_future_complete(self, futuro, timeout_sec=timeout)
        if not futuro.done():
            cliente.remove_pending_request(futuro)
            raise TimeoutError(f'Sem resposta do serviço {cliente.srv_name} em {timeout:.0f} s')
        if futuro.exception() is not None:
            raise futuro.exception()
        return futuro.result()

    # --- serviços -----------------------------------------------------------------
    def mover(self, direcao: str) -> RespostaMovimento:
        requisicao = MoveCmd.Request()
        requisicao.direction = direcao
        resposta = self._chamar(self._cli_mover, requisicao)
        return RespostaMovimento(bool(resposta.success), _celula(resposta.robot_pos),
                                 _celula(resposta.target_pos))

    def obter_mapa(self) -> Grade:
        resposta = self._chamar(self._cli_mapa, GetMap.Request())
        return desachatar(list(resposta.occupancy_grid_flattened),
                          list(resposta.occupancy_grid_shape))

    def solicitar_reset(self) -> str:
        """Pede o reinício do labirinto atual e devolve o nome do mapa.

        Atenção: o simulador responde na hora, mas só aplica o reset no próximo
        quadro do pygame (recarregando imagens, o que leva de ~0,5 s a ~2 s).
        Quem chama deve aguardar a mudança de estado antes de mover o robô.
        """
        requisicao = Reset.Request()
        requisicao.is_random = False
        requisicao.map_name = ''
        resposta = self._chamar(self._cli_reset, requisicao)
        if not resposta.success:
            raise RuntimeError('O simulador recusou o reset')
        return resposta.loaded_map_name

    def reiniciar_observando_mapa(self, timeout: float = 3.0) -> str:
        """Reset que aguarda o /get_map mudar (usado na Parte 1).

        Se nada mudar até o `timeout`, o robô já estava na posição inicial.
        """
        antes = self.obter_mapa()
        nome = self.solicitar_reset()
        prazo = time.monotonic() + timeout
        while time.monotonic() < prazo:
            self.esperar(0.05)
            if self.obter_mapa() != antes:
                break
        self.esperar(MARGEM_RESET)
        return nome

    def reiniciar_observando_sensores(self, timeout: float = 3.0,
                                      assentamento: float = 0.03) -> str:
        """Reset que aguarda a leitura dos sensores mudar (Parte 2, sem /get_map).

        Se nada mudar até o `timeout`, o robô já estava na posição inicial (ou
        num lugar com a mesma vizinhança — as checagens de odometria pegam isso).
        """
        antes = self.ler_sensores(assentamento)
        nome = self.solicitar_reset()
        prazo = time.monotonic() + timeout
        while time.monotonic() < prazo:
            if self.ler_sensores(assentamento) != antes:
                break
        self.esperar(MARGEM_RESET)
        return nome

    # --- sensores -------------------------------------------------------------------
    def ler_sensores(self, assentamento: float = 0.03, timeout: float = 5.0) -> dict[str, str]:
        """Leitura dos 8 sensores feita DEPOIS do último movimento.

        Só aceita mensagens processadas após `assentamento` segundos a partir
        desta chamada: mensagens antigas que ainda estavam na fila são
        consumidas e descartadas nesse intervalo.
        """
        limite = time.monotonic() + assentamento
        prazo = limite + timeout
        while True:
            rclpy.spin_once(self, timeout_sec=0.005)
            if self._leitura is not None and self._instante_leitura >= limite:
                return dict(self._leitura)
            if time.monotonic() > prazo:
                raise TimeoutError(f'Nenhuma mensagem recebida em {TOPICO_SENSORES}')


def executar_rota(cliente: ClienteCullingGames, direcoes: Sequence[str],
                  inicio: Optional[Celula], atraso: float = 0.1,
                  ao_mover: Optional[Callable[[int, RespostaMovimento], None]] = None
                  ) -> RespostaMovimento:
    """Envia a rota ao robô, conferindo cada posição devolvida pelo simulador.

    Devolve a resposta do último movimento (use `.alvo_alcancado`).
    """
    if not direcoes:
        raise ValueError('Rota vazia')
    esperado = inicio
    resposta = None
    for passo, direcao in enumerate(direcoes, start=1):
        resposta = cliente.mover(direcao)
        if esperado is not None:
            esperado = somar(esperado, DIRECOES[direcao])
        if not resposta.sucesso or (esperado is not None and resposta.posicao_robo != esperado):
            raise EstadoInconsistente(
                f'passo {passo} ({direcao}) falhou: robô em {resposta.posicao_robo}, '
                f'esperado {esperado}')
        esperado = resposta.posicao_robo
        if ao_mover is not None:
            ao_mover(passo, resposta)
        if atraso > 0:
            cliente.esperar(atraso)
    return resposta


def analisar_argumentos(parser: argparse.ArgumentParser,
                        argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    """Ignora argumentos do ROS (--ros-args ...) e o separador '--'."""
    argv = list(sys.argv if argv is None else argv)
    proprios = [arg for arg in remove_ros_args(args=argv)[1:] if arg != '--']
    return parser.parse_args(proprios)


def pasta_resultados(base: str, nome_mapa: Optional[str]) -> Path:
    """resultados/<nome do mapa sem .csv>/ (criada se não existir)."""
    pasta = Path(base) / (Path(nome_mapa).stem if nome_mapa else 'mapa_atual')
    pasta.mkdir(parents=True, exist_ok=True)
    return pasta
