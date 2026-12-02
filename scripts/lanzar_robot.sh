#!/usr/bin/env bash
# MODO REAL: rosbridge + driver del controlador + servo + Falcon + pinza + registro.
# El robot puede moverse cuando se activa el Espejo desde Unity: paro de emergencia al alcance.
# Admite argumentos del launch, p. ej.:  ./scripts/lanzar_robot.sh gripper_enabled:=false
set -eo pipefail
RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -f "$RAIZ/ros2_ws/install/setup.bash" ] || { echo "Primero compila: ./scripts/compilar.sh" >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$RAIZ/ros2_ws/install/setup.bash"
exec ros2 launch an5_mock_sim real.launch.py "$@"
