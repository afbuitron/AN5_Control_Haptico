#!/usr/bin/env bash
# =============================================================================
#  Red PC <-> controlador del AN5/FR5: configuración PERMANENTE (una sola vez)
#
#  Uso:   sudo bash configurar_red_robot.sh
#
#  Deja configurado, para siempre (sobrevive a reinicios del PC, a desconectar
#  el adaptador y a cambiar de adaptador):
#
#   1. Perfil "Robot AN5" (IP fija 192.168.58.10/24) válido para CUALQUIER
#      adaptador USB-Ethernet Realtek (nombres enx00e04c68*, p. ej. ...0026 y
#      ...0031), con prioridad sobre los perfiles DHCP "Conexión cableada N".
#      Solo la IP del robot (192.168.58.2/32) se enruta por el cable: el resto
#      del trafico (incluido internet) sigue por la interfaz que ya usaba.
#
#   2. Script de NetworkManager (dispatcher) que desactiva EEE (ahorro de
#      energía Ethernet) en los adaptadores r8152 CADA VEZ que se conectan.
#      Con EEE activo estos adaptadores tienen cortes de 0.4-12 s ("ROBOT
#      INACTIVO", el robot se congela). EEE no se puede dejar apagado de
#      forma permanente con ethtool: se reinicia al reconectar el USB o
#      reiniciar el PC; por eso se reaplica en cada conexión.
#
#  No hace falta repetir nada al entrar en Play en Unity ni al lanzar
#  real.launch.py: el ajuste es del adaptador, no de esos programas.
#
#  Deshacer:
#    sudo rm /etc/NetworkManager/dispatcher.d/90-an5-eee-off
#    nmcli con mod "Robot AN5" match.interface-name "" connection.autoconnect-priority 0
# =============================================================================
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "Ejecuta con sudo:  sudo bash $0" >&2
  exit 1
fi

CON="Robot AN5"
IP_PC="192.168.58.10/24"
IP_ROBOT="192.168.58.2"
PATRON_IFACE="enx00e04c68*"   # OUI 00:e0:4c = Realtek (adaptadores USB-Ethernet)
DISPATCHER=/etc/NetworkManager/dispatcher.d/90-an5-eee-off
ETHTOOL=$(command -v ethtool || true)

if [ -z "$ETHTOOL" ]; then
  echo ">> Instalando ethtool"
  apt-get install -y ethtool
  ETHTOOL=$(command -v ethtool)
fi

# --- 1. Perfil de NetworkManager -------------------------------------------
if ! nmcli -t -f NAME con show | grep -qx "$CON"; then
  echo ">> Creando el perfil '$CON'"
  nmcli con add type ethernet con-name "$CON" ifname "*" ipv4.method manual \
    ipv4.addresses "$IP_PC" >/dev/null
fi

echo ">> Configurando el perfil '$CON' para cualquier adaptador $PATRON_IFACE"
nmcli con mod "$CON" \
  connection.interface-name "" \
  match.interface-name "$PATRON_IFACE" \
  connection.autoconnect yes \
  connection.autoconnect-priority 10 \
  ipv4.method manual \
  ipv4.addresses "$IP_PC" \
  ipv4.never-default yes \
  ipv4.route-metric 900 \
  ipv4.routes "$IP_ROBOT/32 0.0.0.0 10" \
  ipv6.method disabled

# --- 2. Dispatcher: EEE off en cada conexión -------------------------------
echo ">> Instalando $DISPATCHER"
cat > "$DISPATCHER" <<EOF
#!/bin/sh
# AN5: desactiva EEE en adaptadores USB-Ethernet Realtek (r8152) cada vez que
# NetworkManager los levanta. Instalado por configurar_red_robot.sh
IFACE="\$1"
ACTION="\$2"
case "\$ACTION" in
  up|pre-up|reapply) ;;
  *) exit 0 ;;
esac
[ -n "\$IFACE" ] || exit 0
DRV=\$(basename "\$(readlink -f /sys/class/net/\$IFACE/device/driver 2>/dev/null)" 2>/dev/null)
[ "\$DRV" = "r8152" ] || exit 0
if $ETHTOOL --set-eee "\$IFACE" eee off 2>/dev/null; then
  logger -t an5-eee "EEE desactivado en \$IFACE (\$ACTION)"
fi
exit 0
EOF
chown root:root "$DISPATCHER"
chmod 755 "$DISPATCHER"
# pre-up: se aplica antes de que el enlace empiece a usarse.
ln -sf "$DISPATCHER" /etc/NetworkManager/dispatcher.d/pre-up.d/90-an5-eee-off

# --- 3. Aplicar ahora al adaptador conectado --------------------------------
IFACE=$(ip -o link show | awk -F': ' '{print $2}' | grep -E '^enx00e04c68' | head -1 || true)
if [ -z "$IFACE" ]; then
  echo "AVISO: no hay ningún adaptador $PATRON_IFACE conectado ahora."
  echo "       Al conectarlo se configurará solo."
  exit 0
fi

echo ">> Activando '$CON' en $IFACE"
nmcli con up "$CON" ifname "$IFACE" >/dev/null
sleep 2

echo
$ETHTOOL --show-eee "$IFACE" | grep -i "EEE status" || true
echo "Ruta hacia el robot: $(ip route get $IP_ROBOT | head -1)"
echo "Ruta hacia internet: $(ip route get 1.1.1.1 | head -1)"
if ping -c 3 -W 1 "$IP_ROBOT" >/dev/null; then
  echo "OK: el controlador ($IP_ROBOT) responde por $IFACE."
else
  echo "FALLA: $IP_ROBOT no responde. Revisa el cable y que el controlador esté encendido."
  exit 1
fi
