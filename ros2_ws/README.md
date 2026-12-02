# Workspace ROS 2 (Jazzy)

| Paquete | Ejecutables | Para qué sirve |
|---|---|---|
| `an5_falcon` (C++) | `falcon_node` | Lee el Falcon, aplica fuerza y centrado a 1 kHz, calibra |
| `code` (Python) | `publisher_subscriber` (nodo `robot_publisher`) | Posición del robot, servo ServoJ (Espejo), puente de comandos |
| `an5_gripper` (Python) | `gripper_node` | Pinza por Modbus TCP |
| `an5_trials` (Python) | `trial_logger`, `trial_cli`, `registrar_marca`, `analizar_pruebas`, `cuestionarios` | Pruebas de pick and place |
| `fr_ros2` (C++) | `ros2_cmd_server` | Driver del fabricante |
| `frhal_msgs` | — | Mensajes y servicios del driver |
| `an5_mock_sim` (Python) | `mock_cmd_server` | `real.launch.py`, `sim.launch.py` y controlador simulado |

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch an5_mock_sim real.launch.py     # robot real
ros2 launch an5_mock_sim sim.launch.py include_publisher_subscriber:=false   # simulado
ros2 launch an5_falcon falcon.launch.py     # solo el Falcon
```

La IP del controlador (`192.168.58.2`) está fija en `fr_ros2/src/ROS_API.cpp` y
`state_feedback.cpp`; en los nodos de Python es el parámetro `robot_ip`.
Tópicos y parámetros: [`../docs/04_ARQUITECTURA.md`](../docs/04_ARQUITECTURA.md).
