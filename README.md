# AN5 Control Háptico

Teleoperación maestro-esclavo del robot colaborativo **AN5** (plataforma Fairino FR5, 6 GDL)
con la interfaz háptica **Novint Falcon** (3 GDL), usando **ROS 2 Jazzy** y **Unity 6**.

Trabajo de grado de Ingeniería Electrónica y Telecomunicaciones — Universidad del Cauca (FIET), 2026.
**Autores:** Fabio Andrés Valencia Martínez y Andrés Felipe Buitrón Samboni.
**Director:** PhD. Hermes Fabián Vargas Rosero. **Codirector:** PhD. Oscar Andrés Vivas Albán.

| Robot y pinza | Estación del operador |
|---|---|
| ![Robot AN5 con pinza](docs/imagenes/robot_pinza.jpg) | ![Interfaz en Unity](docs/imagenes/estacion_operador.jpg) |

> ⚠️ **Este software mueve un robot real.** Es un prototipo de laboratorio, **no** un sistema de
> seguridad certificado. Mantén el paro de emergencia físico al alcance, despeja la zona y haz la
> primera prueba en Simulación. El botón *Stop* de la pantalla no reemplaza el paro físico.

> ⚠️ **Antes de usar el modo orientación:** el punto de herramienta que calcula Unity está
> **290 mm** por detrás del TCP configurado en el controlador usado en las pruebas (457 mm).
> Mide tu pinza (brida → punta de los dedos), configura el mismo valor en el controlador y en
> `Fr5DhTable.cs`, y verifica a baja velocidad.

## ¿Para qué sirve?

Permite mover el brazo "con la mano": el operador mantiene un botón del Falcon y aleja el mango;
el robot avanza en esa dirección, más rápido cuanto más lejos. Puede trasladar y orientar la
herramienta y abrir o cerrar la pinza, viendo a la vez el robot real y su modelo 3D.

## ¿Cómo funciona?

```mermaid
flowchart LR
    F[Novint Falcon] -- USB --> FN["falcon_node (C++)<br/>fuerza 1 kHz · datos 125 Hz"]
    FN <-- "rosbridge :9090" --> U["Unity: mapeo, IK,<br/>seguridad, robot simulado"]
    U -- "/servo_target" --> RP["robot_publisher<br/>filtro y límites"]
    RP -- "ServoJ (XML-RPC :20003)" --> C[Controlador AN5]
    U -- "/gripper/command" --> G[gripper_node]
    G -- "Modbus TCP :502" --> C
    D["driver fr_ros2"] -- "TCP 8080/8082/8083" --> C
```

El Falcon mueve primero un **robot simulado** en Unity, con la misma cinemática y las mismas reglas
de seguridad; el robot real lo sigue de forma continua (**modo Espejo**). Así solo recibe posturas
ya validadas.

## Requisitos

| | |
|---|---|
| Sistema | Ubuntu 24.04 (x86_64) |
| ROS 2 | Jazzy |
| Unity | 6000.4.6f1 (con Unity Hub) |
| Robot | AN5 / Fairino FR5, software de controlador V3.7.x, IP `192.168.58.2` |
| Maestro | Novint Falcon **con su fuente de alimentación** y mango de 4 botones |
| Pinza | Hitbot EFG-FS (E/S digital) en la salida de herramienta Tool DO0 |
| Red | Cable Ethernet directo PC ↔ controlador |

## Inicio rápido

```bash
git clone https://github.com/afbuitron/AN5_Control_Haptico.git
cd AN5_Control_Haptico
./scripts/instalar.sh                     # dependencias, driver del Falcon y colcon build
sudo ./scripts/configurar_red_robot.sh    # una sola vez por PC
./scripts/verificar.sh                    # comprobación de software y equipos
```

**Sin robot:** abre `AN5_workstation/` en Unity Hub, escena `Assets/Scenes/AN5_sim.unity`, pulsa
*Play*. La aplicación arranca en **Simulación** y no necesita ROS.

**Con robot:**

```bash
./scripts/lanzar_robot.sh                 # dejar la terminal abierta
```
y en Unity: *Play* → botón **Ejec. Real** → esperar **ROBOT CONECTADO**.

## Controles

| Botón del Falcon | Función |
|---|---|
| **FORWARD** | Traslación (mantener pulsado) |
| **CENTER** | Traslación de precisión (mitad de velocidad) |
| **PLUS** | Orientación con la punta anclada (inclinación máx. 10°) |
| **MINUS** | Abrir / cerrar la pinza |

| Tecla | Función |
|---|---|
| **F8** | Activar / desactivar el modo Espejo (el real sigue al simulado) |
| **F9** | Abrir / cerrar la pinza |
| **F10** | Iniciar / cancelar la calibración del Falcon |

Al soltar el botón, el robot se detiene. Detalle completo en [docs/03_MANUAL_DE_USO.md](docs/03_MANUAL_DE_USO.md).

## Estructura

| Carpeta | Contenido |
|---|---|
| [`AN5_workstation/`](AN5_workstation/) | Aplicación de Unity: interfaz, cinemática, simulador, seguridad y modo Espejo |
| [`ros2_ws/`](ros2_ws/) | Workspace ROS 2: Falcon, pinza, servo, driver y registro de pruebas |
| [`drivers/`](drivers/) | Corrección de `libnifalcon`, puente nativo para Unity y regla USB |
| [`scripts/`](scripts/) | Instalar, compilar, configurar la red, lanzar y verificar |
| [`herramientas/`](herramientas/) | Medición de latencias y grabación de trayectorias |
| [`docs/`](docs/) | Instalación, arranque, manual, arquitectura, problemas y pruebas |

## Documentación

1. [Instalación](docs/01_INSTALACION.md)
2. [Arranque y apagado](docs/02_ARRANQUE.md)
3. [Manual de uso](docs/03_MANUAL_DE_USO.md)
4. [Arquitectura, tópicos y parámetros](docs/04_ARQUITECTURA.md)
5. [Solución de problemas](docs/05_SOLUCION_DE_PROBLEMAS.md)
6. [Protocolo de pruebas pick and place](docs/06_PRUEBAS_PICK_AND_PLACE.md)

## Estado y limitaciones

- Teleoperación **unilateral**: no hay retroalimentación de fuerza de contacto.
- La pinza es de dos estados; no se mide su posición ni su fuerza.
- El lazo del operador depende de la frecuencia de Unity y el enlace no es de tiempo real.
- El protocolo de pick and place con participantes está instrumentado pero aún sin resultados.
- La pinza animada y la escena de prueba háptica (23-nov-2026) se probaron solo en simulación.

## Créditos y licencias

Este proyecto se construye sobre trabajo previo de Angel Garzón Sarzosa, Jhoan Simei Sarria y Martín Muñoz
([maamunoz/AN5_workstation](https://github.com/maamunoz/AN5_workstation)), entre otros componentes; ver [NOTICE.md](NOTICE.md).
