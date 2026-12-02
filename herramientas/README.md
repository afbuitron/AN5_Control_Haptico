# Herramientas de medición (`diagnostico/`)

Con el sistema lanzado y el workspace cargado (`source ros2_ws/install/setup.bash`).
Crea antes la carpeta `datos/` donde vayas a ejecutarlas.

| Script | Uso | Mide |
|---|---|---|
| `t_xmlrpc.py` | `python3 t_xmlrpc.py 300 datos/xmlrpc.csv` | Latencia de lectura al controlador (solo lee) |
| `t_rosbridge.py` | `python3 t_rosbridge.py 300 datos/rosbridge.csv` | Ida y vuelta por rosbridge |
| `t_topics.py` | `python3 t_topics.py 300 datos/topics.json` | Frecuencia y huecos de los tópicos |
| `t_falcon.py` | `python3 t_falcon.py 20` | Frecuencia del Falcon |
| `t_pinza.py` | `python3 t_pinza.py 10 datos/pinza.csv` | Respuesta de la pinza. **Acciona la pinza** |
| `grabar_modo.py` | `python3 grabar_modo.py direccion 60` | Posición real y objetivo mientras se opera |
| `grabar_trayectoria.py` | `python3 grabar_trayectoria.py datos/trayectoria.csv` | TCP y pinza (Ctrl+C para terminar) |
| `graficar_trayectoria.py` | `python3 graficar_trayectoria.py datos/trayectoria.csv trayectoria` | Gráfica 3D |

Además: `ros2 bag record /servo_target /current_joint_position` para grabar una sesión.
