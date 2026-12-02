# Instalación desde cero

## 1. Ubuntu y ROS 2
1. Ubuntu 24.04 de 64 bits.
2. Instalar **ROS 2 Jazzy** siguiendo la guía oficial:
   <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html> (paquete `ros-jazzy-desktop`).
3. Comprobar: `source /opt/ros/jazzy/setup.bash && ros2 --help`.

## 2. Este repositorio
```bash
git clone https://github.com/afbuitron/AN5_Control_Haptico.git
cd AN5_Control_Haptico
./scripts/instalar.sh
```
El script (sin `sudo`; lo pide cuando hace falta):

| Paso | Qué hace | Equivalente manual |
|---|---|---|
| Paquetes | compilador, CMake, libusb, Boost, colcon, rosbridge, Python | `sudo apt install ...` |
| USB | regla `udev` para el Falcon (`0403:cb48`) y grupo `plugdev` | copiar `drivers/40-novint-falcon-udev.rules` |
| libnifalcon | la clona en `~/drivers/libnifalcon`, aplica `drivers/libnifalcon-an5.patch` y la compila | ver `drivers/README.md` |
| Puente Unity | genera `libfalcon_bridge.so` en `Assets/Plugins/x86_64` | `g++ -shared ...` |
| ROS 2 | `colcon build` del workspace | `./scripts/compilar.sh` |

Cierra la sesión y vuelve a entrar para que se aplique el grupo `plugdev`.

## 3. Compilar y usar el workspace a mano
```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build                # crea build/, install/ y log/
source install/setup.bash   # en CADA terminal nueva donde se use el proyecto
```
`install/` no se sube a Git: cada equipo la genera. Si moviste la carpeta, borra `build/`,
`install/` y `log/` y vuelve a compilar.

Si `libnifalcon` está en otra ruta:
`colcon build --cmake-args -DNIFALCON_ROOT=/ruta/a/libnifalcon`

## 4. Unity
1. Instalar Unity Hub y el editor **6000.4.6f1** (módulo Linux).
2. *Add project from disk* → carpeta `AN5_workstation/`.
3. La primera apertura tarda varios minutos (importa y descarga paquetes). Pueden aparecer dos
   errores `CS0246 ... GUID` del paquete *Shader Graph*: el *API Updater* de Unity los corrige y
   vuelve a compilar; si pregunta, aceptar la actualización.
4. Abrir `Assets/Scenes/AN5_sim.unity`.

## 5. Red del robot (una sola vez por PC)
```bash
sudo ./scripts/configurar_red_robot.sh
```
Crea el perfil **Robot AN5** (PC `192.168.58.10`), envía por el cable solo el tráfico del robot y
desactiva el ahorro de energía Ethernet (EEE) en adaptadores USB-Ethernet Realtek, que causaba
cortes. Con otro adaptador, ajusta la variable `PATRON_IFACE` del script o configura la IP a mano.

## 6. Comprobación
```bash
./scripts/verificar.sh
```
