"""Utilidades compartidas: carpeta de resultados y archivo de marcas."""

import os
import shutil

import yaml

DEFAULT_OUTPUT_DIR = os.path.expanduser('~/an5_pruebas')

RESULT_FIELDS = [
    'participante', 'interfaz', 'intento', 'origen', 'destino', 'fecha',
    'resultado_declarado', 'exito_tolerancia',
    't_total_s', 't_reaccion_s', 't_agarre_s', 't_transporte_s', 't_ejecucion_s',
    'err_destino_xy_mm', 'err_destino_z_mm', 'err_destino_3d_mm', 'err_origen_xy_mm',
    'longitud_trayectoria_mm', 'vel_media_mm_s', 'n_cierres_pinza',
    'pose_liberacion', 'nota',
]


def output_dir(path=None):
    d = os.path.expanduser(path or DEFAULT_OUTPUT_DIR)
    os.makedirs(os.path.join(d, 'muestras'), exist_ok=True)
    return d


def _template_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('an5_trials'), 'config', 'marcas_plantilla.yaml')
    except Exception:  # noqa: BLE001
        return os.path.join(os.path.dirname(__file__), '..', 'config', 'marcas_plantilla.yaml')


def marks_path(out_dir):
    """Ruta de la copia de trabajo de las marcas; la crea desde la plantilla si no existe."""
    p = os.path.join(out_dir, 'marcas.yaml')
    if not os.path.exists(p):
        tpl = _template_path()
        if os.path.exists(tpl):
            shutil.copy(tpl, p)
        else:
            with open(p, 'w') as f:
                yaml.safe_dump({'marcas': {}, 'pares': []}, f)
    return p


def load_marks(out_dir):
    with open(marks_path(out_dir)) as f:
        data = yaml.safe_load(f) or {}
    marks = {str(k): [float(v) for v in vals] for k, vals in (data.get('marcas') or {}).items()}
    pairs = [list(map(str, p)) for p in (data.get('pares') or [])]
    return marks, pairs


def save_mark(out_dir, name, xyz):
    p = marks_path(out_dir)
    with open(p) as f:
        data = yaml.safe_load(f) or {}
    data.setdefault('marcas', {})[name] = [round(float(v), 2) for v in xyz]
    data.setdefault('pares', [])
    with open(p, 'w') as f:
        f.write('# Marcas del pick and place (mm, marco de la base del AN5). '
                'Actualizado con registrar_marca.\n')
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return p


def parse_csv6(text):
    try:
        v = [float(x) for x in text.split(',')]
    except ValueError:
        return None
    return v if len(v) >= 3 else None
