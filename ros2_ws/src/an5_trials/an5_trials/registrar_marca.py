"""registrar_marca: guarda la posición actual de la punta como marca de la tarea.

Uso:  ros2 run an5_trials registrar_marca O1
Lleva antes la punta del robot justo encima de la marca (a la altura de agarre
o depósito). Promedia 1 s de /current_cartesian_position y escribe la marca en
~/an5_pruebas/marcas.yaml (mm, marco de la base del AN5).
"""

import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from an5_trials.common import output_dir, parse_csv6, save_mark


def main(args=None):
    argv = rclpy.utilities.remove_ros_args(sys.argv)
    if len(argv) < 2:
        print('Uso: ros2 run an5_trials registrar_marca <NOMBRE>   (p. ej. O1, D2)')
        return 1
    name = argv[1]
    rclpy.init(args=args)
    node = Node('registrar_marca')
    samples = []
    node.create_subscription(String, 'current_cartesian_position',
                             lambda m: samples.append(parse_csv6(m.data)), 10)
    t0 = time.monotonic()
    first = None
    while time.monotonic() - t0 < 6.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        if samples and first is None:
            first = time.monotonic()
        if first is not None and time.monotonic() - first > 1.0:
            break
    node.destroy_node()
    rclpy.shutdown()
    samples = [s for s in samples if s]
    if not samples:
        print('No llegó /current_cartesian_position en 6 s: ¿está lanzado real.launch.py?')
        return 1
    xyz = [sum(s[i] for s in samples) / len(samples) for i in range(3)]
    spread = max(max(s[i] for s in samples) - min(s[i] for s in samples) for i in range(3))
    path = save_mark(output_dir(), name, xyz)
    print(f'Marca {name} = ({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm '
          f'[{len(samples)} muestras, dispersión {spread:.2f} mm] -> {path}')
    if spread > 2.0:
        print('AVISO: el robot se movía mientras se registraba; repite con el robot quieto.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
