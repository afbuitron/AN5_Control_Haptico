# Controlador del Novint Falcon

| Archivo | Para qué sirve |
|---|---|
| `libnifalcon-an5.patch` | Corrección de `libnifalcon` (inicialización y liberación del USB) sobre el commit `f7c727a` |
| `falcon_bridge/falcon_bridge.cpp` | Puente en C++ que carga Unity: hilo de E/S a 1 kHz, centrado y fuerza |
| `40-novint-falcon-udev.rules` | Acceso USB sin `sudo` |

`scripts/instalar.sh` hace todo. A mano:
```bash
git clone https://github.com/libnifalcon/libnifalcon.git ~/drivers/libnifalcon
cd ~/drivers/libnifalcon && git checkout f7c727aa24403ea10dc1507d7d396eeb7d55564a
git apply /ruta/AN5_Control_Haptico/drivers/libnifalcon-an5.patch
cmake -S . -B build -DCMAKE_POLICY_VERSION_MINIMUM=3.5 && cmake --build build -j
```
Probar el dispositivo: `~/drivers/libnifalcon/build/bin/falcon_test_cli --help`.
