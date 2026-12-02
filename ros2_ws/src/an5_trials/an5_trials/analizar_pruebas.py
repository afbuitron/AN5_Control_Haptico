"""analizar_pruebas: resume ~/an5_pruebas/resultados.csv (Fase 4, actividad 4).

Uso:  ros2 run an5_trials analizar_pruebas [carpeta]
Genera en <carpeta>/analisis/:
  resumen.md               tablas listas para el documento (por interfaz, participante y par)
  resumen_interfaz.csv     media, desviación, mediana y n de cada métrica por interfaz
  curva_aprendizaje.png    tiempo de ejecución y error por número de intento
  metricas_por_interfaz.png  diagramas de caja de tiempo y error
  trayectoria_<id>.png     vista superior de cada intento con las marcas
"""

import csv
import math
import os
import sys
from collections import defaultdict

import numpy as np

from an5_trials.common import load_marks, output_dir

METRICS = [
    ('t_ejecucion_s', 'Tiempo de ejecución (s)'),
    ('t_agarre_s', 'Tiempo hasta el agarre (s)'),
    ('t_transporte_s', 'Tiempo de transporte (s)'),
    ('err_destino_xy_mm', 'Error de posicionamiento XY (mm)'),
    ('err_destino_z_mm', 'Error en Z (mm)'),
    ('longitud_trayectoria_mm', 'Longitud de trayectoria (mm)'),
    ('vel_media_mm_s', 'Velocidad media (mm/s)'),
    ('n_cierres_pinza', 'Cierres de pinza'),
]


def _f(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def stats(values):
    v = np.array([x for x in values if x is not None], dtype=float)
    if v.size == 0:
        return None
    return {'n': int(v.size), 'media': float(v.mean()), 'de': float(v.std(ddof=1)) if v.size > 1 else 0.0,
            'mediana': float(np.median(v)), 'min': float(v.min()), 'max': float(v.max())}


def success(row):
    return row['resultado_declarado'] == 'exito' and row['exito_tolerancia'] in ('1', 1)


def group_table(rows, key, title):
    groups = defaultdict(list)
    for r in rows:
        groups[r[key] if isinstance(key, str) else key(r)].append(r)
    lines = [f'### {title}', '',
             '| Grupo | n | Éxito | T. ejecución (s) | Error XY (mm) | Error Z (mm) |',
             '|---|---|---|---|---|---|']
    for g in sorted(groups):
        rs = groups[g]
        te = stats([_f(r['t_ejecucion_s']) for r in rs])
        ex = stats([_f(r['err_destino_xy_mm']) for r in rs])
        ez = stats([_f(r['err_destino_z_mm']) for r in rs])

        def fmt(s):
            return f"{s['media']:.2f} ± {s['de']:.2f}" if s else '—'
        rate = 100.0 * sum(success(r) for r in rs) / len(rs)
        lines.append(f'| {g} | {len(rs)} | {rate:.0f} % | {fmt(te)} | {fmt(ex)} | {fmt(ez)} |')
    return lines + ['']


def main():
    base = output_dir(sys.argv[1] if len(sys.argv) > 1 else None)
    path = os.path.join(base, 'resultados.csv')
    if not os.path.exists(path):
        print(f'No existe {path}: aún no hay intentos registrados.')
        return 1
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print('resultados.csv está vacío.')
        return 1
    out = os.path.join(base, 'analisis')
    os.makedirs(out, exist_ok=True)

    # ---------------- resumen por interfaz (CSV)
    by_if = defaultdict(list)
    for r in rows:
        by_if[r['interfaz']].append(r)
    with open(os.path.join(out, 'resumen_interfaz.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['interfaz', 'metrica', 'n', 'media', 'desviacion', 'mediana', 'min', 'max'])
        for itf, rs in sorted(by_if.items()):
            for key, _label in METRICS:
                s = stats([_f(r[key]) for r in rs])
                if s:
                    w.writerow([itf, key, s['n'], round(s['media'], 3), round(s['de'], 3),
                                round(s['mediana'], 3), round(s['min'], 3), round(s['max'], 3)])
            w.writerow([itf, 'tasa_exito_%', len(rs), round(100.0 * sum(success(r) for r in rs) / len(rs), 1),
                        '', '', '', ''])

    # ---------------- markdown
    total = len(rows)
    ok = sum(success(r) for r in rows)
    md = ['# Resultados de las pruebas de pick and place', '',
          f'Intentos registrados: **{total}**; éxito (declarado y dentro de tolerancia): '
          f'**{ok} ({100.0 * ok / total:.0f} %)**.', '',
          'Éxito = el experimentador lo marcó como éxito **y** el error XY al soltar quedó dentro de '
          'la tolerancia configurada en trial_logger (success_tolerance_mm).', '']
    md += group_table(rows, 'interfaz', 'Por interfaz')
    md += group_table(rows, 'participante', 'Por participante')
    md += group_table(rows, lambda r: f"{r['origen']}→{r['destino']}", 'Por par origen→destino')
    md += ['### Todas las métricas por interfaz', '', '| Interfaz | Métrica | n | Media ± DE | Mediana |',
           '|---|---|---|---|---|']
    for itf, rs in sorted(by_if.items()):
        for key, label in METRICS:
            s = stats([_f(r[key]) for r in rs])
            if s:
                md.append(f"| {itf} | {label} | {s['n']} | {s['media']:.2f} ± {s['de']:.2f} | {s['mediana']:.2f} |")
    with open(os.path.join(out, 'resumen.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')

    # ---------------- gráficas
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib no disponible: solo se generan las tablas.')
        plt = None

    if plt:
        # Curva de aprendizaje: número de intento de cada participante.
        fig, axes = plt.subplots(1, 2, figsize=(11, 4))
        for (itf, part), rs in sorted(_group2(rows).items()):
            rs = sorted(rs, key=lambda r: _f(r['intento']) or 0)
            x = [_f(r['intento']) for r in rs]
            axes[0].plot(x, [_f(r['t_ejecucion_s']) for r in rs], marker='o', alpha=0.7, label=f'{part} ({itf})')
            axes[1].plot(x, [_f(r['err_destino_xy_mm']) for r in rs], marker='o', alpha=0.7)
        axes[0].set(xlabel='Intento', ylabel='Tiempo de ejecución (s)', title='Curva de aprendizaje')
        axes[1].set(xlabel='Intento', ylabel='Error XY al soltar (mm)', title='Precisión por intento')
        axes[0].legend(fontsize=7)
        for a in axes:
            a.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'curva_aprendizaje.png'), dpi=150)
        plt.close(fig)

        fig, axes = plt.subplots(1, 2, figsize=(10, 4))
        names = sorted(by_if)
        for ax, (key, label) in zip(axes, [METRICS[0], METRICS[2]]):
            data = [[v for v in (_f(r[key]) for r in by_if[n]) if v is not None] for n in names]
            ax.boxplot([d if d else [np.nan] for d in data], labels=names)
            ax.set(ylabel=label)
            ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'metricas_por_interfaz.png'), dpi=150)
        plt.close(fig)

        marks, _ = load_marks(base)
        for r in rows:
            sample = os.path.join(base, 'muestras', f"{r['participante']}_{r['interfaz']}_t{r['intento']}.csv")
            if not os.path.exists(sample):
                continue
            with open(sample, newline='') as f:
                pts = [(_f(s['x_mm']), _f(s['y_mm'])) for s in csv.DictReader(f)]
            pts = [p for p in pts if None not in p]
            if len(pts) < 2:
                continue
            fig, ax = plt.subplots(figsize=(5, 5))
            ax.plot(*zip(*pts), lw=1.2, label='punta')
            for name, xyz in marks.items():
                is_used = name in (r['origen'], r['destino'])
                ax.plot(xyz[0], xyz[1], 's' if name.startswith('D') else 'o',
                        ms=9 if is_used else 5, alpha=1.0 if is_used else 0.35)
                ax.annotate(name, (xyz[0], xyz[1]), textcoords='offset points', xytext=(5, 5))
            ax.set(xlabel='X (mm)', ylabel='Y (mm)', aspect='equal',
                   title=f"{r['participante']} {r['interfaz']} intento {r['intento']}: "
                         f"{r['origen']}→{r['destino']}")
            ax.grid(alpha=0.3)
            fig.tight_layout()
            fig.savefig(os.path.join(out, f"trayectoria_{r['participante']}_{r['interfaz']}_t{r['intento']}.png"), dpi=120)
            plt.close(fig)

    print(f'{total} intentos analizados. Resultados en {out}/ (resumen.md, resumen_interfaz.csv, gráficas).')
    return 0


def _group2(rows):
    g = defaultdict(list)
    for r in rows:
        g[(r['interfaz'], r['participante'])].append(r)
    return g


if __name__ == '__main__':
    sys.exit(main())
