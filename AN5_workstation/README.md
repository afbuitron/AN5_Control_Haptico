# Aplicación de Unity (estación del operador)

Unity **6000.4.6f1**. Escenas: `Assets/Scenes/AN5_sim.unity` (principal) y
`AN5_PruebaHaptica.unity` (háptica virtual, sin robot).

| Script (`Assets/`) | Para qué sirve |
|---|---|
| `Scripts/Controllers/FalconCartesianController.cs` | Convierte el gesto del Falcon en movimiento: modos, escalas y orientación |
| `Scripts/Hardware/FalconRosSource.cs` · `FalconNative.cs` | Leer el Falcon por ROS 2 o con el plugin nativo |
| `Scripts/Hardware/HitbotGripperController.cs` | Pinza (ROS 2 o Modbus directo) |
| `Scripts/Hardware/RosLink.cs` | Conexión con rosbridge con reconexión |
| `Scripts/IK/FR5AnalyticIK.cs` · `Fr5DhTable.cs` | Cinemática inversa analítica y parámetros DH |
| `Scripts/LocalForwardKinematics.cs` | Cinemática directa |
| `Scripts/ToolWorkspaceSafety.cs` | Caja de seguridad de la punta |
| `ControlArticular.cs` | Canal común de movimiento manual con validación |
| `Scripts/Sim/LocalRobotSimulator.cs` | Robot simulado (maestro del modo Espejo) |
| `Scripts/Sim/RealMirrorController.cs` | Envía la postura al robot real (F8) |
| `Scripts/Sim/RobotMode.cs` | Selección Simulación / Ejec. Real / Espejo |
| `Ros2CommandSender.cs` · `JointPositionSubscriber.cs` | Comandos y realimentación |

`routines/` contiene trayectorias de ejemplo. Los plugins del Falcon están en
`Assets/Plugins/x86_64` (compilados en Ubuntu 24.04; `scripts/instalar.sh` los regenera).
