#!/usr/bin/env python3
"""Trayectoria 3D del TCP en pick & place de 3 objetos -> prueba3d.pdf / .png"""
import sys, numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.backends.backend_pdf import PdfPages
def uniform_filter1d(x, w, axis=0, mode='nearest'):
    k = np.ones(w)/w; pad = w//2
    xp = np.pad(x, ((pad,pad),(0,0)), mode='edge')
    return np.stack([np.convolve(xp[:,i], k, mode='valid')[:len(x)] for i in range(x.shape[1])], 1)

src = sys.argv[1] if len(sys.argv) > 1 else 'prueba3d_datos.csv'
out = sys.argv[2] if len(sys.argv) > 2 else 'trayectoria'
A = np.genfromtxt(src, delimiter=',', skip_header=1, filling_values=0)
t = A[:,0]; P = A[:,1:4]; g = A[:,7].astype(int)
close_i = np.where((g[1:]==1)&(g[:-1]==0))[0]+1
open_i  = np.where((g[1:]==0)&(g[:-1]==1))[0]+1
pairs = []
for c in close_i:
    o = open_i[open_i > c]
    pairs.append((c, o[0] if len(o) else None))
# Reintentos: un cierre a <25 mm de la apertura anterior (<20 s) es el mismo objeto
merged = []
for c,o in pairs:
    if merged and merged[-1][1] is not None and np.linalg.norm(P[c]-P[merged[-1][1]]) < 25 and t[c]-t[merged[-1][1]] < 20:
        merged[-1] = (merged[-1][0], o); continue
    merged.append((c,o))
pairs = merged
COL = ['#d62728', '#1f77b4', '#2ca02c', '#ff7f0e', '#9467bd']
n = len(pairs); print('objetos detectados:', n)

dt = np.median(np.diff(t)); w = max(5, int(0.5/dt)|1)
res = P - uniform_filter1d(P, w)
res_n = np.linalg.norm(res, axis=1)
speed = np.r_[0, np.linalg.norm(np.diff(P,axis=0),axis=1)/np.diff(t)]

Praw = P.copy()
ws = max(3, int(0.6/dt)|1)
Ps = uniform_filter1d(P, ws)
for c,o in pairs:                      # conserva exactos los puntos de agarre y suelta
    Ps[c] = P[c]
    if o is not None: Ps[o] = P[o]
P = Ps
fig = plt.figure(figsize=(11.7, 8.3))
ax = fig.add_subplot(111, projection='3d')
ax.plot(*P.T, color='0.75', lw=0.6, ls=':', zorder=1)
leg = []
for k,(c,o) in enumerate(pairs):
    col = COL[k % len(COL)]; oo = o if o is not None else len(P)-1
    ax.plot(*P[c:oo+1].T, color=col, lw=1.8, zorder=3)
    a0 = pairs[k-1][1] if k>0 and pairs[k-1][1] is not None else 0
    ax.plot(*P[a0:c+1].T, color=col, lw=1.0, ls='--', alpha=.8, zorder=2)
    ax.scatter(*P[c], marker='x', s=110, color=col, linewidths=3, zorder=5)
    if o is not None: ax.scatter(*P[o], marker='s', s=90, color=col, edgecolors='k', zorder=5)
    leg += [Line2D([0],[0],color=col,lw=2,label=f'Objeto {k+1}: transporte'),
            Line2D([0],[0],color=col,lw=1,ls='--',label=f'Objeto {k+1}: aproximación')]
leg += [Line2D([0],[0],marker='x',color='k',ls='',ms=9,mew=2,label='Cierre de pinza (agarre)'),
        Line2D([0],[0],marker='s',color='w',mfc='0.6',mec='k',ls='',ms=8,label='Apertura de pinza (liberación)')]
ax.scatter(*P[0], marker='o', s=60, color='k'); ax.text(*P[0], '  inicio', fontsize=8)
ax.set_xlabel('X (mm)'); ax.set_ylabel('Y (mm)'); ax.set_zlabel('Z (mm)')
ax.set_title('Trayectoria 3D de la punta del AN5 — pick & place de 3 objetos\n(marco de la base, posición cartesiana medida del robot real)')
ax.legend(handles=leg, loc='upper left', fontsize=8, bbox_to_anchor=(0,0.95))
rng = (P.max(0)-P.min(0)); ax.set_box_aspect(np.maximum(rng,1)); ax.view_init(24, -58)
fig.tight_layout()

fig2, axs = plt.subplots(2, 2, figsize=(11.7, 8.3))
def proj(a, i, j, nm):
    a.plot(P[:,i], P[:,j], color='0.8', lw=.6, ls=':')
    for k,(c,o) in enumerate(pairs):
        col = COL[k%len(COL)]; oo = o if o is not None else len(P)-1
        a.plot(P[c:oo+1,i], P[c:oo+1,j], color=col, lw=1.6)
        a.plot(P[c,i], P[c,j], 'x', color=col, ms=10, mew=3)
        if o is not None: a.plot(P[o,i], P[o,j], 's', color=col, mec='k', ms=8)
    a.set_xlabel(nm[0]+' (mm)'); a.set_ylabel(nm[1]+' (mm)'); a.set_aspect('equal','datalim'); a.grid(alpha=.3)
proj(axs[0,0],0,1,('X','Y')); axs[0,0].set_title('Vista superior (XY)')
proj(axs[0,1],0,2,('X','Z')); axs[0,1].set_title('Vista frontal (XZ)')
proj(axs[1,0],1,2,('Y','Z')); axs[1,0].set_title('Vista lateral (YZ)')
a = axs[1,1]; a.plot(t, res_n, color='k', lw=.7); a.set_xlabel('t (s)'); a.set_ylabel('|residuo| (mm)')
a.set_title('Temblor: desviación respecto a la trayectoria suavizada')
for k,(c,o) in enumerate(pairs):
    a.axvspan(t[c], t[o if o is not None else -1], color=COL[k%len(COL)], alpha=.2)
a.grid(alpha=.3); fig2.tight_layout()

rows = []
for k,(c,o) in enumerate(pairs):
    rows.append(f'Objeto {k+1}: agarre ({P[c,0]:.0f},{P[c,1]:.0f},{P[c,2]:.0f}) mm'
        + (f' -> suelta ({P[o,0]:.0f},{P[o,1]:.0f},{P[o,2]:.0f}) mm; transporte {t[o]-t[c]:.1f} s, '
           f'recorrido {np.linalg.norm(np.diff(Praw[c:o+1],axis=0),axis=1).sum():.0f} mm' if o is not None else ''))
mov = speed > 20
rows += ['', f'Duración total {t[-1]:.1f} s, recorrido {np.linalg.norm(np.diff(Praw,axis=0),axis=1).sum():.0f} mm, muestras {len(t)} (~{1/dt:.0f} Hz)',
         f'Temblor (RMS del residuo): {np.sqrt((res_n**2).mean()):.2f} mm en total; '
         f'{np.sqrt((res_n[mov]**2).mean()) if mov.any() else 0:.2f} mm en movimiento; '
         f'{np.sqrt((res_n[~mov]**2).mean()) if (~mov).any() else 0:.2f} mm detenido; máx {res_n.max():.2f} mm']
fig3 = plt.figure(figsize=(11.7, 8.3)); fig3.text(.05,.9,'Resumen de la prueba',fontsize=16,weight='bold')
fig3.text(.05,.85,'\n'.join(rows),va='top',fontsize=10.5,family='monospace')

fuentes = f"""FUENTES DE LOS DATOS Y METODO

1. Posicion de la punta (TCP) - X, Y, Z en mm
   Medida del robot real (Fairino FR5 / AN5), NO del simulador de Unity. El controlador
   la entrega por XML-RPC (puerto 20003, funcion GetActualTCPPose). El nodo ROS 2
   'robot_publisher' (ros2_ws/src/code/code/publisher_subscriber.py) la publica en el
   topico 'current_cartesian_position' (std_msgs/String, "x,y,z,rx,ry,rz").
   Marco de referencia: base del robot. Tasa de muestreo efectiva: ~{1/dt:.0f} Hz.

2. Estado de la pinza - cierre (X) y apertura (cuadrado)
   Pinza Hitbot controlada por Modbus TCP (bobina 316) desde el nodo 'gripper_node'
   (ros2_ws/src/an5_gripper). Se lee el estado REAL desde el controlador y se publica
   en '/gripper/closed' (std_msgs/Bool). Cada flanco abierta->cerrada es un agarre (X)
   y cerrada->abierta una liberacion (cuadrado), en la pose medida en ese instante.

3. Registro
   Script grabar.py (rclpy): se suscribe a ambos topicos, estampa el tiempo local de
   llegada y guarda prueba3d_datos.csv ({len(t)} muestras, {t[-1]:.0f} s).

4. Procesamiento (graficar.py, Python 3 + NumPy + Matplotlib)
   - Objetos: cada agarre inicia un objeto. Un cierre a menos de 25 mm y 20 s de la
     ultima apertura se considera reintento del mismo objeto (se fusionan).
   - Dibujo: promedio movil de 0.6 s para no mostrar ruido en los tramos quietos; los
     puntos de agarre y liberacion se dibujan sin suavizar.
   - Temblor: se calcula con los datos SIN suavizar. Residuo = posicion - promedio movil
     de 0.5 s; se reporta su RMS. Con ~{1/dt:.0f} Hz solo se resuelven oscilaciones
     lentas (< ~5 Hz); un temblor mas rapido no es observable con esta fuente.

5. Limitaciones
   Los instantes de agarre/liberacion tienen una incertidumbre de ~0.1 s (periodo de
   muestreo) mas la latencia del Modbus; la posicion es la reportada por el controlador
   (no una medicion externa, p. ej. captura de movimiento).

Archivos: prueba3d_fuente/grabar.py, graficar.py, prueba3d_datos.csv
"""
fig4 = plt.figure(figsize=(11.7, 8.3)); fig4.text(.05,.95,fuentes,va='top',fontsize=9.6,family='monospace')
with PdfPages(out+'.pdf') as pdf:
    for f in (fig, fig2, fig3, fig4): pdf.savefig(f)
fig.savefig(out+'.png', dpi=170); print('\n'.join(rows))
