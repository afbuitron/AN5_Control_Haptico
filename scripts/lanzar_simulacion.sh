#!/usr/bin/env bash
# MODO SIMULADO: rosbridge + controlador simulado (no necesita el brazo).
# No ejecutar al mismo tiempo que lanzar_robot.sh.
# Por defecto NO arranca el nodo que habla XML-RPC con 192.168.58.2, así no toca un robot conectado.
set -eo pipefail
RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -f "$RAIZ/ros2_ws/install/setup.bash" ] || { echo "Primero compila: ./scripts/compilar.sh" >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$RAIZ/ros2_ws/install/setup.bash"
exec ros2 launch an5_mock_sim sim.launch.py include_publisher_subscriber:=false "$@"
