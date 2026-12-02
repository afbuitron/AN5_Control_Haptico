# Solución de problemas

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| `-1002: Can not connect to robot controller` | Sin red hacia el robot | `ping 192.168.58.2`; revisar cable. El lanzamiento reintenta cada 5 s |
| `[RED AN5] AVISO: EEE ACTIVO` | Ahorro de energía del adaptador | `sudo ./scripts/configurar_red_robot.sh` |
| «ROBOT INACTIVO» intermitente | Cable o adaptador | Cambiar cable; la consola indica la duración de cada corte |
| Falcon en `ESPERANDO_DISPOSITIVO` | Unity lo tiene abierto, o permisos USB | Fuente = Auto en `FalconController`; revisar grupo `plugdev` |
| El Falcon no envía datos nuevos | Falta su fuente de alimentación | Enchufar y reconectar el USB |
| `No se encontro libnifalcon` al compilar | Ruta distinta | `NIFALCON_ROOT=/ruta ./scripts/compilar.sh` |
| `DllNotFoundException: falcon_bridge` en Unity | Puente compilado en otro sistema | `./scripts/instalar.sh --sin-sistema` |
| `[FALCON SEGURIDAD] Movimiento bloqueado` | La punta saldría de la caja | Mover en otra dirección o ajustar la caja a tu mesa |
| `[ESPEJO] El nodo detuvo el robot` | `COMM`: red; error de seguimiento: demasiado rápido | Corregir y reactivar con F8 |
| La pinza no responde | Modbus o cableado de Tool DO0 | `ros2 topic echo /gripper/status` |
| `N bloqueo(s) del controlador resueltos con reintento` | Normal: ~1 de cada 700 llamadas queda colgada | Nada |
| Errores `CS0246 GUID` en la primera apertura | Paquete Shader Graph | El API Updater los corrige solo |
