"""trial_cli: consola del experimentador para las pruebas de pick and place.

Uso:  ros2 run an5_trials trial_cli
Pide participante e interfaz, recorre los pares origen->destino de marcas.yaml
(o los que se escriban) y para cada intento:
  ENTER = empieza el intento   ->  el participante hace la tarea
  ENTER = termina              ->  e (éxito) / f (fallo) / c (cancelar) + nota
Las métricas las calcula trial_logger (debe estar corriendo: lo lanza real.launch.py).
"""

import json
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from an5_trials.common import load_marks, output_dir


class TrialCli(Node):
    def __init__(self):
        super().__init__('trial_cli')
        self.pub = self.create_publisher(String, '/trial/control', 10)
        self.create_subscription(String, '/trial/event', self._on_event, 10)
        self.last_fin = None
        self.fin_event = threading.Event()

    def send(self, text):
        m = String()
        m.data = text
        self.pub.publish(m)

    def _on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        kind = ev.get('evento')
        if kind in ('movimiento', 'agarre', 'liberacion'):
            print(f'   · {kind}' + (f" en {ev['pose']}" if ev.get('pose') else ''))
        elif kind == 'inicio' and ev.get('avisos'):
            print(f"   ! {ev['avisos']}")
        elif kind == 'error':
            print(f"   ! {ev.get('mensaje')}")
        elif kind == 'fin':
            self.last_fin = ev
            self.fin_event.set()


def ask(prompt, default=''):
    v = input(f'{prompt}' + (f' [{default}]' if default else '') + ': ').strip()
    return v or default


def main(args=None):
    rclpy.init(args=args)
    node = TrialCli()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    out = output_dir()
    marks, pairs = load_marks(out)
    print(f'\n=== Pruebas pick and place AN5 — resultados en {out} ===')
    print(f"Marcas registradas: {', '.join(sorted(marks)) or 'ninguna (usa registrar_marca)'}")
    try:
        part = ask('Participante (p. ej. P01)', 'P01')
        interfaz = ask('Interfaz (falcon / xbox / sliders)', 'falcon')
        reps = int(ask('Repeticiones de cada par', '3'))
        if not pairs:
            o = ask('Origen'), ask('Destino')
            pairs = [list(o)]
        plan = [p for _ in range(reps) for p in pairs]
        intento = int(ask('Número del primer intento', '1'))
        print(f'\n{len(plan)} intentos planificados. Ctrl+C para salir.\n')
        for origen, destino in plan:
            input(f'Intento {intento}: {origen} -> {destino}.  ENTER para EMPEZAR ')
            node.send(f'inicio participante={part} interfaz={interfaz} intento={intento} '
                      f'origen={origen} destino={destino}')
            input('   ...en curso.  ENTER para TERMINAR ')
            r = ask('   Resultado: e=éxito, f=fallo, c=cancelar', 'e').lower()
            if r.startswith('c'):
                node.send('cancelar')
                print('   intento cancelado (no se cuenta; se repetirá)\n')
                continue
            nota = ask('   Nota (opcional)')
            node.fin_event.clear()
            node.send(f"fin resultado={'exito' if r.startswith('e') else 'fallo'}" + (f' nota={nota}' if nota else ''))
            if node.fin_event.wait(3.0) and node.last_fin:
                f = node.last_fin
                print(f"   -> t_ejecucion={f.get('t_ejecucion_s')} s, error destino XY={f.get('err_destino_xy_mm')} mm, "
                      f"éxito por tolerancia={f.get('exito_tolerancia')}\n")
            else:
                print('   ! trial_logger no respondió: ¿está corriendo?\n')
            intento += 1
        print('Plan completado. Analiza con:  ros2 run an5_trials analizar_pruebas')
    except (KeyboardInterrupt, EOFError):
        print('\nSaliendo.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
