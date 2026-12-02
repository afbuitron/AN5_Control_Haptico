"""cuestionarios: puntúa SUS y NASA-TLX (Fase 4, evaluación cualitativa).

Uso:  ros2 run an5_trials cuestionarios [carpeta]
Lee <carpeta>/sus.csv y <carpeta>/nasa_tlx.csv (plantillas en
share/an5_trials/config; se copian a la carpeta si no existen) y escribe
<carpeta>/analisis/cuestionarios.md y cuestionarios.csv.

SUS (System Usability Scale, Brooke 1996): 10 ítems de 1 a 5.
  Ítems impares aportan (respuesta - 1), pares (5 - respuesta); suma x 2.5 -> 0..100.
  Referencia habitual: 68 = media; > 80.3 = excelente; < 51 = pobre.
NASA-TLX "raw" (RTLX, Hart 2006): 6 subescalas de 0 a 100; carga = media simple.
  En 'rendimiento' 0 = perfecto y 100 = fracaso (escala original).
"""

import csv
import os
import shutil
import sys

import numpy as np

from an5_trials.common import output_dir

TLX = ['mental', 'fisica', 'temporal', 'rendimiento', 'esfuerzo', 'frustracion']


def _ensure(base, name):
    p = os.path.join(base, name)
    if not os.path.exists(p):
        try:
            from ament_index_python.packages import get_package_share_directory
            tpl = os.path.join(get_package_share_directory('an5_trials'), 'config',
                               name.replace('.csv', '_plantilla.csv'))
            shutil.copy(tpl, p)
            print(f'Creado {p} desde la plantilla (contiene una fila de EJEMPLO: bórrala).')
        except Exception:  # noqa: BLE001
            pass
    return p


def sus_score(answers):
    if len(answers) != 10 or any(a < 1 or a > 5 for a in answers):
        raise ValueError('SUS requiere 10 respuestas entre 1 y 5')
    s = sum((a - 1) if i % 2 == 0 else (5 - a) for i, a in enumerate(answers))
    return s * 2.5


def sus_grade(score):
    if score > 80.3:
        return 'A (excelente)'
    if score >= 68:
        return 'B/C (sobre la media)'
    if score >= 51:
        return 'D (bajo la media)'
    return 'F (pobre)'


def main():
    base = output_dir(sys.argv[1] if len(sys.argv) > 1 else None)
    out = os.path.join(base, 'analisis')
    os.makedirs(out, exist_ok=True)
    md = ['# Evaluación cualitativa', '']
    rows_out = []

    p = _ensure(base, 'sus.csv')
    if os.path.exists(p):
        scores = []
        md += ['## SUS (usabilidad, 0-100)', '', '| Participante | SUS | Grado |', '|---|---|---|']
        with open(p, newline='') as f:
            for r in csv.DictReader(f):
                try:
                    s = sus_score([int(r[f'q{i}']) for i in range(1, 11)])
                except (KeyError, ValueError) as e:
                    print(f"SUS {r.get('participante')}: fila inválida ({e})")
                    continue
                scores.append(s)
                md.append(f"| {r['participante']} | {s:.1f} | {sus_grade(s)} |")
                rows_out.append([r['participante'], 'SUS', s])
        if scores:
            v = np.array(scores)
            md += ['', f'**Media SUS = {v.mean():.1f} ± {v.std(ddof=1) if v.size > 1 else 0:.1f}** '
                   f'(n = {v.size}) → {sus_grade(v.mean())}.', '']

    p = _ensure(base, 'nasa_tlx.csv')
    if os.path.exists(p):
        per_scale = {k: [] for k in TLX}
        totals = []
        md += ['## NASA-TLX (carga de trabajo, 0-100; menor es mejor)', '',
               '| Participante | ' + ' | '.join(TLX) + ' | RTLX |', '|---' * (len(TLX) + 2) + '|']
        with open(p, newline='') as f:
            for r in csv.DictReader(f):
                try:
                    vals = [float(r[k]) for k in TLX]
                except (KeyError, ValueError) as e:
                    print(f"NASA-TLX {r.get('participante')}: fila inválida ({e})")
                    continue
                total = float(np.mean(vals))
                totals.append(total)
                for k, v in zip(TLX, vals):
                    per_scale[k].append(v)
                md.append(f"| {r['participante']} | " + ' | '.join(f'{v:.0f}' for v in vals) + f' | {total:.1f} |')
                rows_out.append([r['participante'], 'RTLX', total])
        if totals:
            md += ['', '| Subescala | Media ± DE |', '|---|---|']
            for k in TLX:
                v = np.array(per_scale[k])
                md.append(f'| {k} | {v.mean():.1f} ± {v.std(ddof=1) if v.size > 1 else 0:.1f} |')
            v = np.array(totals)
            md += ['', f'**RTLX medio = {v.mean():.1f} ± {v.std(ddof=1) if v.size > 1 else 0:.1f}** (n = {v.size}).', '']

    with open(os.path.join(out, 'cuestionarios.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')
    with open(os.path.join(out, 'cuestionarios.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['participante', 'instrumento', 'puntuacion'])
        w.writerows(rows_out)
    print(f'Cuestionarios puntuados -> {out}/cuestionarios.md')
    return 0


if __name__ == '__main__':
    sys.exit(main())
