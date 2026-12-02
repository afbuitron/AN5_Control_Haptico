#!/usr/bin/env bash
# Comprobación rápida antes de una sesión. Solo lee; no mueve nada.
RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ok()  { printf '  \033[32m[ OK ]\033[0m %s\n' "$*"; }
mal() { printf '  \033[31m[FALTA]\033[0m %s\n' "$*"; }
chk() { local texto="$1"; shift; if "$@" >/dev/null 2>&1; then ok "$texto"; else mal "$texto"; fi; }
echo "Software"
chk "ROS 2 Jazzy" test -f /opt/ros/jazzy/setup.bash
chk "rosbridge_server" test -d /opt/ros/jazzy/share/rosbridge_server
chk "libnifalcon compilada" test -f "${NIFALCON_ROOT:-$HOME/drivers/libnifalcon}/build/lib/libnifalcon.so"
chk "workspace compilado" test -f "$RAIZ/ros2_ws/install/setup.bash"
chk "Unity 6000.4.6f1" test -x "$HOME/Unity/Hub/Editor/6000.4.6f1/Editor/Unity"
echo "Hardware"
chk "Novint Falcon en USB (0403:cb48)" sh -c 'lsusb -d 0403:cb48 | grep -q .'
chk "Regla udev del Falcon" test -f /etc/udev/rules.d/40-novint-falcon-udev.rules
chk "El controlador 192.168.58.2 responde" ping -c1 -W1 192.168.58.2
echo "Ruta hacia el robot: $(ip route get 192.168.58.2 2>/dev/null | head -1)"
