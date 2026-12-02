#!/usr/bin/env python3
"""Ciclos abrir/cerrar de la pinza por /gripper/set (SetBool; responde cuando el controlador confirma).
Mide: orden->respuesta del servicio, y orden->cambio visto en /gripper/closed."""
import sys, time, csv
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from std_msgs.msg import Bool
N = int(sys.argv[1]); out = sys.argv[2]; dwell = float(sys.argv[3]) if len(sys.argv)>3 else 2.0
rclpy.init(); n = Node('t_pinza'); cli = n.create_client(SetBool, '/gripper/set')
seen = []; n.create_subscription(Bool, '/gripper/closed', lambda m: seen.append((time.perf_counter(), bool(m.data))), 50)
assert cli.wait_for_service(5.0), 'sin servicio /gripper/set'
for _ in range(20): rclpy.spin_once(n, timeout_sec=0.05)
rows = []
for i in range(N):
    for close in (True, False):
        seen.clear(); t0 = time.perf_counter()
        fut = cli.call_async(SetBool.Request(data=close))
        while not fut.done() and time.perf_counter()-t0 < 3: rclpy.spin_once(n, timeout_sec=0.002)
        t_resp = (time.perf_counter()-t0)*1000 if fut.done() else float('nan')
        ok = fut.done() and fut.result().success
        t_end = time.perf_counter()+dwell
        while time.perf_counter() < t_end: rclpy.spin_once(n, timeout_sec=0.005)
        ch = [(t-t0)*1000 for t,v in seen if v == close]
        rows.append((i, 'cerrar' if close else 'abrir', round(t_resp,2), int(bool(ok)), round(ch[0],2) if ch else ''))
        print(rows[-1], flush=True)
with open(out,'w') as f: w=csv.writer(f); w.writerow(['ciclo','orden','ms_respuesta','ok','ms_topico']); w.writerows(rows)
