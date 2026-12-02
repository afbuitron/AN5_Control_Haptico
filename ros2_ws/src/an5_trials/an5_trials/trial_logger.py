"""trial_logger: registro automático de los intentos de pick and place (Fase 4).

Escucha el sistema sin intervenir en el control y, por cada intento, mide:
  - t_total_s       inicio del intento (orden del experimentador) -> fin
  - t_reaccion_s    inicio -> primer movimiento de la punta (> motion_threshold_mm)
  - t_agarre_s      inicio -> cierre de la pinza (agarre)
  - t_transporte_s  agarre -> apertura de la pinza (liberación)
  - t_ejecucion_s   primer movimiento -> liberación (métrica principal de tiempo)
  - err_destino_*   pose de la punta al liberar vs marca de destino (XY, Z, 3D)
  - err_origen_xy   pose al agarrar vs marca de origen
  - longitud de la trayectoria, velocidad media y número de cierres de la pinza
  - exito_tolerancia: err_destino_xy <= success_tolerance_mm y hubo liberación
Guarda una fila por intento en <output_dir>/resultados.csv y las muestras de la
punta en <output_dir>/muestras/<participante>_<interfaz>_t<intento>.csv.

Control (std_msgs/String en /trial/control; lo envía trial_cli):
  "inicio participante=P01 interfaz=falcon intento=1 origen=O1 destino=D3"
  "fin resultado=exito nota=texto libre"      (resultado = exito | fallo)
  "cancelar"
Eventos (std_msgs/String JSON en /trial/event): inicio, movimiento, agarre,
liberacion, fin, cancelado, error.
"""

import csv
import datetime
import json
import math
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from an5_trials.common import RESULT_FIELDS, load_marks, output_dir, parse_csv6


def _kv(text):
    """'a=1 b=2 nota=texto con espacios' -> dict (nota se come el resto)."""
    out = {}
    padded = ' ' + text
    i = padded.find(' nota=')
    if i >= 0:
        out['nota'] = padded[i + 6:].strip()
        padded = padded[:i]
    for tok in padded.split():
        if '=' in tok:
            k, v = tok.split('=', 1)
            out[k.strip()] = v.strip()
    return out


class TrialLogger(Node):
    def __init__(self):
        super().__init__('trial_logger')
        self.out_dir = output_dir(self.declare_parameter('output_dir', '~/an5_pruebas').value)
        self.motion_threshold = float(self.declare_parameter('motion_threshold_mm', 2.0).value)
        self.tolerance = float(self.declare_parameter('success_tolerance_mm', 15.0).value)

        self.pub_event = self.create_publisher(String, '/trial/event', 10)
        self.create_subscription(String, '/trial/control', self._on_control, 10)
        self.create_subscription(String, 'current_cartesian_position', self._on_pose, 50)
        self.create_subscription(Bool, '/gripper/closed', self._on_gripper, 10)

        self.pose = None          # última pose [x,y,z,...] mm
        self.pose_time = 0.0
        self.gripper_closed = None
        self.trial = None
        self.get_logger().info(f'trial_logger listo. Resultados en {self.out_dir}')

    # ------------------------------------------------------------------ util
    def _event(self, kind, **data):
        data.update({'evento': kind, 't': round(time.monotonic(), 3)})
        if self.trial:
            data.setdefault('participante', self.trial['participante'])
            data.setdefault('intento', self.trial['intento'])
        msg = String()
        msg.data = json.dumps(data, ensure_ascii=False)
        self.pub_event.publish(msg)
        self.get_logger().info(f'[{kind}] ' + ', '.join(f'{k}={v}' for k, v in data.items()
                                                        if k not in ('evento', 't')))

    @staticmethod
    def _dist(a, b, dims=3):
        return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(dims)))

    # --------------------------------------------------------------- entradas
    def _on_pose(self, msg):
        p = parse_csv6(msg.data)
        if p is None:
            return
        now = time.monotonic()
        self.pose, self.pose_time = p, now
        tr = self.trial
        if not tr:
            return
        if tr['start_pose'] is None:
            tr['start_pose'] = p
        if tr['last_pose'] is not None:
            tr['path'] += self._dist(p, tr['last_pose'])
        tr['last_pose'] = p
        if tr['t_motion'] is None and self._dist(p, tr['start_pose']) > self.motion_threshold:
            tr['t_motion'] = now
            self._event('movimiento')
        tr['writer'].writerow([round(now - tr['t0'], 3), *[round(v, 2) for v in p[:6]],
                               '' if self.gripper_closed is None else int(self.gripper_closed)])

    def _on_gripper(self, msg):
        closed = bool(msg.data)
        prev, self.gripper_closed = self.gripper_closed, closed
        tr = self.trial
        if not tr or prev is None or prev == closed:
            return
        now = time.monotonic()
        if closed:
            tr['n_closes'] += 1
            if tr['t_grasp'] is None:
                tr['t_grasp'], tr['grasp_pose'] = now, self.pose
                self._event('agarre', pose=self._fmt(self.pose))
        elif tr['t_grasp'] is not None and tr['t_release'] is None:
            tr['t_release'], tr['release_pose'] = now, self.pose
            self._event('liberacion', pose=self._fmt(self.pose))

    @staticmethod
    def _fmt(p):
        return '' if p is None else '(' + ', '.join(f'{v:.1f}' for v in p[:3]) + ')'

    def _on_control(self, msg):
        text = msg.data.strip()
        cmd = text.split(' ', 1)[0].lower()
        args = _kv(text[len(cmd):].strip())
        if cmd == 'inicio':
            self._start(args)
        elif cmd == 'fin':
            self._finish(args)
        elif cmd == 'cancelar':
            self._close_samples()
            self.trial = None
            self._event('cancelado')
        else:
            self._event('error', mensaje=f'orden desconocida: {text}')

    # --------------------------------------------------------------- intento
    def _start(self, a):
        if self.trial:
            self._close_samples()
            self._event('error', mensaje='se inició un intento sin cerrar el anterior; el anterior se descarta')
        marks, _ = load_marks(self.out_dir)
        part = a.get('participante', 'P00')
        interfaz = a.get('interfaz', 'falcon')
        intento = a.get('intento', '0')
        name = f'{part}_{interfaz}_t{intento}.csv'
        f = open(os.path.join(self.out_dir, 'muestras', name), 'w', newline='')
        w = csv.writer(f)
        w.writerow(['t_s', 'x_mm', 'y_mm', 'z_mm', 'rx_deg', 'ry_deg', 'rz_deg', 'pinza_cerrada'])
        self.trial = {
            'participante': part, 'interfaz': interfaz, 'intento': intento,
            'origen': a.get('origen', ''), 'destino': a.get('destino', ''),
            'marks': marks, 't0': time.monotonic(), 'fecha': datetime.datetime.now().isoformat(timespec='seconds'),
            'start_pose': self.pose, 'last_pose': None, 'path': 0.0,
            't_motion': None, 't_grasp': None, 't_release': None,
            'grasp_pose': None, 'release_pose': None, 'n_closes': 0,
            'file': f, 'writer': w,
        }
        warn = []
        for key in ('origen', 'destino'):
            if self.trial[key] and self.trial[key] not in marks:
                warn.append(f'marca {self.trial[key]} no registrada')
        if self.pose is None or time.monotonic() - self.pose_time > 2.0:
            warn.append('sin pose reciente del robot (¿robot_publisher en marcha?)')
        self._event('inicio', interfaz=interfaz, origen=self.trial['origen'],
                    destino=self.trial['destino'], avisos='; '.join(warn))

    def _close_samples(self):
        if self.trial and self.trial.get('file'):
            self.trial['file'].close()
            self.trial['file'] = None

    def _finish(self, a):
        tr = self.trial
        if not tr:
            self._event('error', mensaje='fin sin intento en curso')
            return
        now = time.monotonic()
        self._close_samples()
        marks = tr['marks']
        dest = marks.get(tr['destino'])
        orig = marks.get(tr['origen'])
        rel = tr['release_pose']

        def dt(a_, b_):
            return '' if a_ is None or b_ is None else round(b_ - a_, 3)

        err_xy = err_z = err_3d = err_o = ''
        if rel is not None and dest is not None:
            err_xy = round(self._dist(rel, dest, 2), 2)
            err_z = round(abs(rel[2] - dest[2]), 2)
            err_3d = round(self._dist(rel, dest, 3), 2)
        if tr['grasp_pose'] is not None and orig is not None:
            err_o = round(self._dist(tr['grasp_pose'], orig, 2), 2)
        t_exec = dt(tr['t_motion'], tr['t_release'])
        exito_tol = int(err_xy != '' and err_xy <= self.tolerance)
        row = {
            'participante': tr['participante'], 'interfaz': tr['interfaz'], 'intento': tr['intento'],
            'origen': tr['origen'], 'destino': tr['destino'], 'fecha': tr['fecha'],
            'resultado_declarado': a.get('resultado', ''), 'exito_tolerancia': exito_tol,
            't_total_s': round(now - tr['t0'], 3),
            't_reaccion_s': dt(tr['t0'], tr['t_motion']),
            't_agarre_s': dt(tr['t0'], tr['t_grasp']),
            't_transporte_s': dt(tr['t_grasp'], tr['t_release']),
            't_ejecucion_s': t_exec,
            'err_destino_xy_mm': err_xy, 'err_destino_z_mm': err_z, 'err_destino_3d_mm': err_3d,
            'err_origen_xy_mm': err_o,
            'longitud_trayectoria_mm': round(tr['path'], 1),
            'vel_media_mm_s': (round(tr['path'] / t_exec, 2) if t_exec not in ('', 0) else ''),
            'n_cierres_pinza': tr['n_closes'],
            'pose_liberacion': self._fmt(rel), 'nota': a.get('nota', ''),
        }
        path = os.path.join(self.out_dir, 'resultados.csv')
        new = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=RESULT_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        self.trial = None
        self._event('fin', **{k: row[k] for k in (
            'resultado_declarado', 'exito_tolerancia', 't_ejecucion_s', 'err_destino_xy_mm')})


def main(args=None):
    rclpy.init(args=args)
    node = TrialLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._close_samples()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
