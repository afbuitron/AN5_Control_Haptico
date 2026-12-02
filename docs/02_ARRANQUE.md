# Arranque y apagado

Cada paso tiene una comprobación: **si falla, no continuar.**

## Antes de encender
- Zona de trabajo despejada y paro de emergencia al alcance.
- Falcon con **fuente de alimentación** y USB (sin la fuente se detecta pero no envía datos).
- Cable Ethernet del controlador al PC.

## Secuencia
1. Encender el **controlador**, esperar 1–2 minutos y liberar el paro de emergencia.
2. Comprobar la red: `ping -c 3 192.168.58.2` (0 % de pérdida). Si no responde,
   `ip route get 192.168.58.2` debe salir por el adaptador del cable, no por la Wi-Fi.
3. Terminal 1 (dejar abierta): `./scripts/lanzar_robot.sh`.
   **No tocar el mango** durante la referenciación del Falcon (unos 10 s). Debe aparecer:
   - `[RED AN5] Controlador 192.168.58.2 responde`
   - `Falcon inicializado (bucle de E/S a 1 kHz)`
   - `Pinza Hitbot por Modbus ...`
4. Unity: escena `AN5_sim` → *Play* → **Ejec. Real** → la píldora debe decir **ROBOT CONECTADO**.
   La dirección de rosbridge por defecto es `ws://localhost:9090` (panel Configuración).
5. (Si cambió el puesto o el operador) **F10** para calibrar el Falcon.
6. Pulsar un botón de movimiento: se activa el modo **Espejo**. Primer movimiento despacio.

## Argumentos del lanzamiento
```bash
./scripts/lanzar_robot.sh falcon_enabled:=false    # sin Falcon
./scripts/lanzar_robot.sh gripper_enabled:=false   # sin pinza
./scripts/lanzar_robot.sh trials_enabled:=false    # sin registro de pruebas
```

## Apagado
1. **F8** (desactiva el Espejo) y salir de *Play*.
2. Terminal 1: **Ctrl+C**.
3. Apagar el controlador.

## Sin robot
- Solo Unity en **Simulación**: no requiere nada más.
- Probar el camino por ROS: `./scripts/lanzar_simulacion.sh` y en Unity **Ejec. Real**.
  En este modo no se arranca `robot_publisher`, así que Unity no recibe la posición del robot
  simulado por los tópicos de texto; sirve para comprobar rosbridge y el envío de comandos.

No ejecutar la simulación y el modo real al mismo tiempo.
