# Arquitectura del sistema de teleoperación maestro-esclavo del AN5

Documento de referencia técnica: nodos, tópicos, servicios, parámetros y scripts de
Unity. 
## 1. Visión general

```
                 ┌──────────────────────────── PC de la estación ────────────────────────────┐
 Novint Falcon ──USB──► an5_falcon/falcon_node ──/falcon/position, /falcon/buttons──┐          │
 (maestro)       ◄─fuerza, centrado 1 kHz─┘     ◄─/falcon/force, /falcon/center_hold │          │
                                                                                    ▼          │
                              rosbridge_websocket (:9090, JSON) ◄────────► Unity (estación del │
                                                                          operador)            │
                                                                          · mapeo Falcon→robot │
                                                                          · IK analítica FR5   │
                                                                          · caja de seguridad  │
                                                                          · robot simulado     │
                                                                            maestro (Espejo)   │
                     ┌──/servo_target, /servo_enable◄───────────────────────┘                  │
                     ▼                                                                         │
           code/publisher_subscriber (robot_publisher) ──XML-RPC ServoJ 8-16 ms──┐             │
           an5_gripper/gripper_node ─────────────────────Modbus TCP :502───────┐ │             │
           fr_ros2/ros2_cmd_server (driver) ─────────────TCP 8080/8082/8083───┐│ │             │
           an5_trials/trial_logger (solo escucha)                             ││ │             │
                 └────────────────────────────────────────────────────────────┼┼─┼─────────────┘
                                                                     Cable Ethernet
                                                                              ▼▼ ▼
                                                    Controlador Fairino del AN5 (192.168.58.2)
                                                    + pinza Hitbot EFG-FS en Tool DO0
```

**Decisión de diseño.** El lazo maestro-esclavo se cierra en Unity: el Falcon mueve un
robot **simulado** (con la misma IK y la misma caja de seguridad que se ven en pantalla)
y el robot real lo sigue en continuo por ServoJ (modo Espejo). ROS 2 es la capa de
adquisición (Falcon), comunicación, servo y periféricos (pinza, registro). Ventajas:
la validación de seguridad se hace sobre el mismo modelo 3D que ve el operador, el
operador recibe realimentación visual del robot real y del simulado, y el robot real
solo recibe consignas ya validadas y con velocidad/aceleración limitadas.

**Mediciones (18-nov-2026, sistema completo en Ejec. Real).**

| Tramo | Valor |
|---|---|
| Falcon → nodo (bucle del dispositivo) | 1 kHz |
| `/falcon/position` publicado | 125,5 Hz |
| Ping al controlador (1500 paquetes) | 0 % pérdida; mediana 0,34 ms, máx. 1,41 ms |
| Lectura XML-RPC (40 940 llamadas) | 0 fallos; mediana 2,09 ms, p99 3,86 ms |
| rosbridge ida y vuelta (14 750 mensajes) | mediana 0,86 ms, p99 3,47 ms |
| Posición articular publicada | 27,6 Hz |
| Pinza: orden → confirmación del controlador | mediana 2,29 ms |
| Retardo consigna de Unity → movimiento del robot | mediana 120–130 ms |

## 2. Paquetes ROS 2 (`ros2_ws/src`)

| Paquete | Lenguaje | Función |
|---|---|---|
| `an5_falcon` | C++ | Adquisición del Falcon, centrado y fuerza a 1 kHz, calibración |
| `an5_gripper` | Python | Pinza Hitbot por Modbus TCP |
| `an5_trials` | Python | Registro de pruebas, métricas, cuestionarios |
| `code` | Python | `robot_publisher`: posición del robot, ServoJ (Espejo), puente de comandos |
| `fr_ros2` | C++ | Driver del fabricante (comandos por TCP, estado no tiempo real) |
| `frhal_msgs` | IDL | Mensajes/servicios del driver |
| `an5_mock_sim` | Python | Launch `real.launch.py`/`sim.launch.py` y simulador del controlador |

Lanzamiento completo: `ros2 launch an5_mock_sim real.launch.py`
(argumentos: `falcon_enabled`, `gripper_enabled`, `trials_enabled`, `movej_blend_t`).

## 3. Tópicos y servicios

### Falcon (`an5_falcon/falcon_node`)

| Nombre | Tipo | Dir. | Descripción |
|---|---|---|---|
| `/falcon/position` | `geometry_msgs/Vector3` | pub 125 Hz | Posición del mango (mm, ejes del Falcon) |
| `/falcon/buttons` | `std_msgs/UInt32` | pub 125 Hz | Máscara: bit0 PLUS, bit1 FORWARD, bit2 CENTER, bit3 MINUS (0 al calibrar) |
| `/falcon/joy` | `sensor_msgs/Joy` | pub 125 Hz | Igual, formato estándar (axes en m) |
| `/falcon/status` | `std_msgs/String` | pub 2 Hz | `OK`, `ESPERANDO_DISPOSITIVO`, `SIN_DATOS`, `CALIBRANDO` |
| `/falcon/calibration` | `std_msgs/String` | pub (latched + 0,5 Hz) | `valid=;center_mm=;axis_map=;min_mm=;max_mm=;fecha=;version=` |
| `/falcon/calibration_status` | `std_msgs/String` | pub | Instrucciones y resultado del asistente |
| `/falcon/force` | `geometry_msgs/Vector3` | sub | Fuerza externa (N); se anula si no llega en 250 ms |
| `/falcon/center_hold` | `std_msgs/Bool` | sub | Activa/desactiva el centrado del mango |
| `/falcon/calibration_cmd` | `std_msgs/String` | sub | `iniciar` / `cancelar` (tecla F10 en Unity) |
| `/falcon/calibrate` | `std_srvs/Trigger` | srv | Inicia la calibración |
| `/falcon/calibrate_cancel` | `std_srvs/Trigger` | srv | La cancela |

Parámetros (`an5_falcon/config/falcon_params.yaml`): `publish_rate_hz` (125),
`center_stiffness_n_per_m` (80), `center_damping_ns_per_m` (4), `center_max_force_n` (6),
`force_limit_n` (10), `init_retry_s` (2), `stale_warn_s` (10),
`calibration_file` (`~/.config/an5/falcon_calibration.yaml`).

### Pinza (`an5_gripper/gripper_node`)

| Nombre | Tipo | Dir. | Descripción |
|---|---|---|---|
| `/gripper/command` | `std_msgs/Bool` | sub | `true` = cerrar (lo usa Unity, botón MINUS / F9) |
| `/gripper/closed` | `std_msgs/Bool` | pub 1 Hz + cambios | Estado real leído del controlador |
| `/gripper/status` | `std_msgs/String` | pub 1 Hz | `OK`, `SIN_CONEXION`, `DESCONOCIDO` |
| `/gripper/set` | `std_srvs/SetBool` | srv | Cerrar/abrir; responde con la confirmación |
| `/gripper/toggle` | `std_srvs/Trigger` | srv | Alterna |

Parámetros: `robot_ip`, `modbus_port` (502), `coil_address` (316 = Tool DO0),
`active_signal_opens` (true), `keepalive_s` (1), `send_retry_window_s` (1).

### Robot (`code/publisher_subscriber`, nodo `robot_publisher`)

| Nombre | Tipo | Dir. | Descripción |
|---|---|---|---|
| `current_joint_position` | `std_msgs/String` | pub ~25-50 Hz | `j1..j6` (grados) |
| `current_cartesian_position` | `std_msgs/String` | pub ~10-25 Hz | `x,y,z,rx,ry,rz` (mm, grados) |
| `api_command` | `std_msgs/String` | sub | Comandos de la API (`MoveJ(...)`, `StopMotion()`...) → servicio del driver |
| `servo_target` | `std_msgs/String` | sub | Postura del simulado (Espejo), 6 ángulos |
| `servo_enable` | `std_msgs/String` | sub | `1`/`0`: activa/desactiva el modo servo |
| `servo_status` | `std_msgs/String` | pub | `ACTIVE`, `IDLE:...`, `FAULT:...` |

Parámetros principales: `servo_max_speed_deg_s` (15), `servo_max_accel_deg_s2` (80),
`servo_cmd_t` (0,012), `servo_target_filter_s` (0,04), `servo_catchup_extra_deg_s` (0,5),
`servo_watchdog_s` (0,5), `servo_max_follow_error_deg` (5), `fast_rpc_timeout_s` (0,05),
`fast_rpc_retries` (3). Cada parámetro está comentado en el código con su motivo y la
medición que lo justifica.

### Pruebas (`an5_trials/trial_logger`)

| Nombre | Tipo | Dir. | Descripción |
|---|---|---|---|
| `/trial/control` | `std_msgs/String` | sub | `inicio participante= interfaz= intento= origen= destino=`, `fin resultado= nota=`, `cancelar` |
| `/trial/event` | `std_msgs/String` (JSON) | pub | `inicio`, `movimiento`, `agarre`, `liberacion`, `fin` |

## 4. Scripts de Unity (`AN5_workstation/Assets`)

| Script | Función |
|---|---|
| `Scripts/Controllers/FalconCartesianController.cs` | Teleoperación con el Falcon: fuente (Auto/Nativo/ROS2), mapeo de ejes, control por velocidad, modos dirección/precisión/orientación, IK, activación del Espejo |
| `Scripts/Hardware/FalconRosSource.cs` | Falcon desde ROS 2 (`/falcon/*`), calibración con F10 |
| `Scripts/Hardware/FalconNative.cs`, `FalconButtonMap.cs` | Plugin nativo y mapa de botones |
| `Scripts/Hardware/HitbotGripperController.cs` | Pinza: transporte Auto/ModbusDirecto/ROS2 |
| `Scripts/Hardware/RosLink.cs` | Suscripción/anuncio con reconexión automática a rosbridge |
| `Scripts/Sim/LocalRobotSimulator.cs` | Robot simulado (maestro en Espejo) con seguimiento sincronizado |
| `Scripts/Sim/RealMirrorController.cs` | Modo Espejo: transmite el simulado a `servo_target` (F8) |
| `Scripts/Sim/RobotMode.cs` | Modo Simulación / Ejec. Real / Espejo |
| `ControlArticular.cs` | Canal común de movimiento manual con las reglas de seguridad |
| `Scripts/ToolWorkspaceSafety.cs` | Caja de seguridad de la punta |
| `Ros2CommandSender.cs`, `JointPositionSubscriber.cs` | Comandos y realimentación por rosbridge |
| `Scripts/RobotPillStatus.cs` | Indicador ROBOT CONECTADO / INACTIVO con diagnóstico de cortes |

## 5. Seguridad (capas)

1. **Unity, antes de mover el simulado:** límites articulares, IK sin solución, caja de
   seguridad de la punta, máximo 10° de diferencia con la posición medida, inclinación
   máxima de 10° en orientación.
2. **Unity, antes de enviar al real (Espejo):** la transición medida→objetivo vuelve a
   pasar por la caja; si no, el real se queda en la última postura segura.
3. **Nodo servo:** velocidad (15 °/s) y aceleración (80 °/s²) limitadas, perro guardián
   (0,5 s sin objetivos → sale del modo servo), error de seguimiento > 5° → parada y FAULT.
4. **Controlador:** límites propios del fabricante y paro de emergencia.
