#!/usr/bin/env python3
"""Graba la pose cartesiana real (mm) y el estado de la pinza a CSV. Ctrl+C para terminar."""
import sys, time, csv
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool

out = sys.argv[1] if len(sys.argv) > 1 else 'prueba3d_datos.csv'

class Rec(Node):
    def __init__(self):
        super().__init__('prueba3d_rec')
        self.f = open(out, 'w', newline=''); self.w = csv.writer(self.f)
        self.w.writerow(['t','x','y','z','rx','ry','rz','pinza'])
        self.t0 = None; self.g = ''; self.n = 0
        self.create_subscription(String, 'current_cartesian_position', self.pose, 50)
        self.create_subscription(Bool, '/gripper/closed', self.grip, 10)
    def pose(self, m):
        try: p = [float(v) for v in m.data.split(',')][:6]
        except ValueError: return
        t = time.time()
        if self.t0 is None: self.t0 = t
        self.w.writerow([round(t-self.t0,4), *p, self.g]); self.n += 1
        if self.n % 100 == 0: self.f.flush(); print(f'\r{self.n} muestras, pinza={self.g}', end='', flush=True)
    def grip(self, m):
        self.g = int(m.data)

rclpy.init(); n = Rec()
try: rclpy.spin(n)
except KeyboardInterrupt: pass
n.f.close(); print(f'\nGuardado {out} ({n.n} muestras)')
