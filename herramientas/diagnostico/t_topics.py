#!/usr/bin/env python3
"""Registra instantes de llegada de mensajes ROS 2 para medir tasa e intervalos (jitter, huecos)."""
import sys, time, json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
dur = float(sys.argv[1]); out = sys.argv[2]
class N(Node):
    def __init__(s):
        super().__init__('t_topics'); s.d = {}
        for name, typ in [('current_joint_position',String),('current_cartesian_position',String),
                          ('servo_status',String),('/gripper/closed',Bool),('/gripper/status',String)]:
            s.d[name] = []
            s.create_subscription(typ, name, lambda m, n=name: s.d[n].append(time.perf_counter()), 100)
rclpy.init(); n = N(); t_end = time.time()+dur
while time.time() < t_end: rclpy.spin_once(n, timeout_sec=0.05)
json.dump(n.d, open(out,'w')); print({k:len(v) for k,v in n.d.items()})
