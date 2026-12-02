#!/usr/bin/env bash
# =============================================================================
#  Instalación completa de la teleoperación del AN5 con Novint Falcon
#
#  Uso (como usuario normal, NO con sudo):
#     ./scripts/instalar.sh                 instala todo
#     ./scripts/instalar.sh --sin-sistema   omite apt y udev (no pide sudo)
#
#  Qué hace:
#     1. Comprueba Ubuntu y ROS 2 Jazzy.
#     2. Instala los paquetes del sistema (apt).
#     3. Da permiso de acceso USB al Falcon (regla udev, grupo plugdev).
#     4. Descarga y compila libnifalcon con la corrección de este proyecto.
#     5. Compila el puente nativo del Falcon para Unity.
#     6. Compila el workspace ROS 2 (colcon).
#
#  Variables opcionales:
#     NIFALCON_ROOT  carpeta de libnifalcon   (por defecto ~/drivers/libnifalcon)
#     NIFALCON_REPO  origen del repositorio   (por defecto el oficial en GitHub)
# =============================================================================
set -eo pipefail

RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NIFALCON_ROOT="${NIFALCON_ROOT:-$HOME/drivers/libnifalcon}"
NIFALCON_REPO="${NIFALCON_REPO:-https://github.com/libnifalcon/libnifalcon.git}"
NIFALCON_COMMIT=f7c727aa24403ea10dc1507d7d396eeb7d55564a
CON_SISTEMA=1
[ "${1:-}" = "--sin-sistema" ] && CON_SISTEMA=0

paso() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
error() { printf '\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }

[ "$(id -u)" -ne 0 ] || error "Ejecuta sin sudo; el script lo pide cuando lo necesita."

paso "1/6 Comprobando el sistema"
. /etc/os-release
[ "${VERSION_ID:-}" = "24.04" ] || echo "AVISO: probado en Ubuntu 24.04; este equipo es ${PRETTY_NAME:-desconocido}."
[ -f /opt/ros/jazzy/setup.bash ] || error "No está ROS 2 Jazzy. Instálalo primero (docs/01_INSTALACION.md)."

if [ "$CON_SISTEMA" = 1 ]; then
  paso "2/6 Instalando paquetes del sistema"
  sudo apt-get update
  sudo apt-get install -y build-essential cmake git ethtool zenity \
    libusb-1.0-0-dev libboost-all-dev \
    python3-colcon-common-extensions python3-yaml python3-numpy python3-matplotlib \
    ros-jazzy-rosbridge-server

  paso "3/6 Permisos USB para el Novint Falcon"
  sudo cp "$RAIZ/drivers/40-novint-falcon-udev.rules" /etc/udev/rules.d/
  sudo udevadm control --reload-rules
  sudo udevadm trigger
  sudo usermod -aG plugdev "$USER"
else
  paso "2/6 y 3/6 omitidos (--sin-sistema)"
fi

paso "4/6 libnifalcon en $NIFALCON_ROOT"
if [ ! -d "$NIFALCON_ROOT/.git" ]; then
  git clone "$NIFALCON_REPO" "$NIFALCON_ROOT"
  git -C "$NIFALCON_ROOT" checkout -q "$NIFALCON_COMMIT"
fi
PARCHE="$RAIZ/drivers/libnifalcon-an5.patch"
if git -C "$NIFALCON_ROOT" apply --reverse --check "$PARCHE" 2>/dev/null; then
  echo "La corrección ya estaba aplicada."
elif git -C "$NIFALCON_ROOT" apply --check "$PARCHE" 2>/dev/null; then
  git -C "$NIFALCON_ROOT" apply "$PARCHE"
  echo "Corrección aplicada."
else
  error "El parche no se puede aplicar sobre $NIFALCON_ROOT (¿otra versión?). Borra la carpeta o define NIFALCON_ROOT."
fi
cmake -S "$NIFALCON_ROOT" -B "$NIFALCON_ROOT/build" -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build "$NIFALCON_ROOT/build" -j"$(nproc)"

paso "5/6 Puente nativo del Falcon para Unity"
PLUGINS="$RAIZ/AN5_workstation/Assets/Plugins/x86_64"
g++ -O2 -std=c++17 -shared -fPIC \
  -I "$NIFALCON_ROOT/include" -I "$NIFALCON_ROOT/build/include" \
  "$RAIZ/drivers/falcon_bridge/falcon_bridge.cpp" \
  -L "$NIFALCON_ROOT/build/lib" -lnifalcon -pthread -Wl,-rpath,'$ORIGIN' \
  -o "$PLUGINS/libfalcon_bridge.so"
cp "$NIFALCON_ROOT/build/lib/libnifalcon.so.1.0.2" "$PLUGINS/libnifalcon.so.1.0.2"

paso "6/6 Compilando el workspace ROS 2"
"$RAIZ/scripts/compilar.sh"

paso "Instalación terminada"
cat <<FIN
Siguientes pasos:
  * Si es la primera vez: cierra la sesión y vuelve a entrar (grupo plugdev).
  * Red del robot (una sola vez):  sudo ./scripts/configurar_red_robot.sh
  * Probar sin robot:              ./scripts/lanzar_simulacion.sh
  * Con el robot real:             ./scripts/lanzar_robot.sh
FIN
