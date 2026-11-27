#!/bin/bash
# Carrega o ROS 2 Jazzy e, se já compilado, o workspace /ws antes de executar
# o comando recebido. Ex.: docker compose exec ros /ros_entrypoint.sh ros2 node list
set -e
source /opt/ros/jazzy/setup.bash
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi
exec "$@"
