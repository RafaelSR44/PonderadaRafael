# =============================================================================
# Ubuntu 24.04 (Noble) + ROS 2 Jazzy + pygame
#
# Imagem usada para executar o simulador "Culling Games" e a solução da
# atividade ponderada (pacote cg_navegacao). Construída e executada pelo
# Docker Engine dentro do WSL 2; a janela do pygame aparece no Windows via WSLg.
# =============================================================================
FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
# Versão do pacote oficial que configura o repositório apt do ROS 2
# (https://github.com/ros-infrastructure/ros-apt-source/releases)
ARG ROS_APT_SOURCE_VERSION=1.3.0

ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=jazzy \
    PYTHONUNBUFFERED=1

# 1) Repositório oficial do ROS 2 (método recomendado na documentação do Jazzy)
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl \
 && curl -fsSL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo "${UBUNTU_CODENAME}")_all.deb" \
 && dpkg -i /tmp/ros2-apt-source.deb \
 && rm -f /tmp/ros2-apt-source.deb \
 && rm -rf /var/lib/apt/lists/*

# 2) ROS 2 Jazzy (ros-base), ferramentas de build (colcon) e pygame
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-base \
      ros-dev-tools \
      build-essential \
      python3-pygame \
      python3-pytest \
 && rm -rf /var/lib/apt/lists/*

# 3) Ambiente: todo terminal do container já carrega o ROS 2 e o workspace
COPY docker/ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh \
 && echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
 && echo 'if [ -f /ws/install/setup.bash ]; then source /ws/install/setup.bash; fi' >> /root/.bashrc

WORKDIR /ws
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
