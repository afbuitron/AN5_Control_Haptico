#!/usr/bin/env python3
"""Latencia de llamadas XML-RPC al controlador (lectura GetActualJointPosDegree, solo lectura).
Una conexion nueva por llamada (el controlador cierra la conexion tras cada respuesta)."""
import sys, time, xmlrpc.client, csv
dur = float(sys.argv[1]); out = sys.argv[2]
rows = []; t_end = time.time()+dur; fails = 0
while time.time() < t_end:
    t0 = time.perf_counter(); ok = 1
    try:
        p = xmlrpc.client.ServerProxy('http://192.168.58.2:20003/RPC2', allow_none=True)
        r = p.GetActualJointPosDegree(1)
        ok = 1 if r and r[0] == 0 else 0
    except Exception: ok = 0
    dt = (time.perf_counter()-t0)*1000
    rows.append((round(time.time(),3), round(dt,3), ok))
    time.sleep(0.005)
with open(out,'w') as f: w=csv.writer(f); w.writerow(['t','ms','ok']); w.writerows(rows)
print(len(rows),'llamadas')
