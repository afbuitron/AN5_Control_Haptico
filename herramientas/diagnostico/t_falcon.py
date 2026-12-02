#!/usr/bin/env python3
"""Registra /falcon/position durante N segundos -> datos/falcon_pos.json.  uso: t_falcon.py <segundos>"""
import os
os.makedirs("datos", exist_ok=True)
import sys,time,json,rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
dur=float(sys.argv[1]); rclpy.init(); n=Node('t_falcon'); d=[]
n.create_subscription(Vector3,'/falcon/position',lambda m:d.append((time.perf_counter(),m.x,m.y,m.z)),1000)
t=time.time()+dur
while time.time()<t: rclpy.spin_once(n,timeout_sec=0.05)
json.dump(d,open('datos/falcon_pos.json','w')); print(len(d))
