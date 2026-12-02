#!/usr/bin/env python3
"""Graba articulaciones reales, TCP y objetivo de servo mientras el operador usa un modo.
uso: grabar_modo.py <modo> <segundos>   -> datos/mov_<modo>.csv"""
import sys, time, csv, rclpy
from rclpy.node import Node
from std_msgs.msg import String
import os; os.makedirs('datos', exist_ok=True)
modo = sys.argv[1]; dur = float(sys.argv[2])
class R(Node):
    def __init__(s):
        super().__init__('grabar_modo'); s.rows = []; s.t0 = None
        for top,k in [('current_joint_position','q'),('current_cartesian_position','p'),('servo_target','tgt')]:
            s.create_subscription(String, top, lambda m,k=k: s.add(k,m.data), 100)
    def add(s,k,txt):
        t = time.time()
        if s.t0 is None: s.t0 = t
        try: v = [float(x) for x in txt.split(',')][:6]
        except ValueError: return
        s.rows.append([round(t-s.t0,4),k]+v)
rclpy.init(); n = R(); t_end = time.time()+dur
try:
    while time.time() < t_end: rclpy.spin_once(n, timeout_sec=0.05)
except KeyboardInterrupt: pass
with open(f'datos/mov_{modo}.csv','w',newline='') as f:
    w = csv.writer(f); w.writerow(['t','tipo','a','b','c','d','e','f']); w.writerows(n.rows)
from collections import Counter; print(modo, Counter(r[1] for r in n.rows))
