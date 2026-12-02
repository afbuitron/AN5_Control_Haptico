#!/usr/bin/env python3
"""Ida y vuelta por rosbridge (WebSocket :9090): publica en /lat_test y recibe el eco de su propia suscripcion.
Cliente WebSocket minimo (RFC 6455) para no depender de librerias."""
import socket, os, base64, struct, json, time, sys, csv, select
dur = float(sys.argv[1]); out = sys.argv[2]
s = socket.create_connection(('127.0.0.1', 9090)); s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
key = base64.b64encode(os.urandom(16)).decode()
s.sendall(f'GET / HTTP/1.1\r\nHost: 127.0.0.1:9090\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n'.encode())
buf = b''
while b'\r\n\r\n' not in buf: buf += s.recv(4096)
buf = buf.split(b'\r\n\r\n',1)[1]
def send(obj):
    d = json.dumps(obj).encode(); m = os.urandom(4); n = len(d)
    h = bytes([0x81]) + (bytes([0x80|n]) if n<126 else bytes([0x80|126])+struct.pack('>H',n)) + m
    s.sendall(h + bytes(b ^ m[i%4] for i,b in enumerate(d)))
def recv_msgs():
    global buf
    r,_,_ = select.select([s],[],[],0.002)
    if r:
        c = s.recv(65536)
        if not c: raise SystemExit('cerrado')
        buf += c
    out_ = []
    while len(buf) >= 2:
        n = buf[1] & 0x7f; o = 2
        if n == 126:
            if len(buf)<4: break
            n = struct.unpack('>H',buf[2:4])[0]; o = 4
        elif n == 127:
            if len(buf)<10: break
            n = struct.unpack('>Q',buf[2:10])[0]; o = 10
        if len(buf) < o+n: break
        if buf[0]&0x0f == 1: out_.append(json.loads(buf[o:o+n]))
        buf = buf[o+n:]
    return out_
send({'op':'advertise','topic':'/lat_test','type':'std_msgs/String'})
send({'op':'subscribe','topic':'/lat_test','type':'std_msgs/String'})
time.sleep(0.5); recv_msgs()
rows = []; sent = {}; t_end = time.time()+dur; i = 0; nxt = time.perf_counter()
while time.time() < t_end:
    now = time.perf_counter()
    if now >= nxt:
        send({'op':'publish','topic':'/lat_test','msg':{'data':f'{i}:{now!r}'}}); sent[i]=now; i+=1; nxt += 0.02   # 50 Hz
    for m in recv_msgs():
        try: k,t0 = m['msg']['data'].split(':'); rows.append((int(k),(time.perf_counter()-float(t0))*1000))
        except Exception: pass
time.sleep(0.5)
for m in recv_msgs():
    try: k,t0 = m['msg']['data'].split(':'); rows.append((int(k),(time.perf_counter()-float(t0))*1000))
    except Exception: pass
with open(out,'w') as f: w=csv.writer(f); w.writerow(['seq','ms']); w.writerows(rows)
print('enviados',i,'recibidos',len(rows))
