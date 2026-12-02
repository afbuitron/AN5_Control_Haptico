#!/usr/bin/env bash
# Compila el workspace ROS 2. Repetir cada vez que se cambie algo en ros2_ws/src.
set -eo pipefail
RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NIFALCON_ROOT="${NIFALCON_ROOT:-$HOME/drivers/libnifalcon}"
source /opt/ros/jazzy/setup.bash
cd "$RAIZ/ros2_ws"
colcon build --cmake-args -DNIFALCON_ROOT="$NIFALCON_ROOT"
echo "Listo. Para usarlo en una terminal:  source $RAIZ/ros2_ws/install/setup.bash"
