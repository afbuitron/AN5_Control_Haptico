# Protocolo de pruebas experimentales — pick and place teleoperado

Herramientas: paquete `an5_trials` (`trial_logger`, `trial_cli`, `registrar_marca`,
`analizar_pruebas`, `cuestionarios`). Resultados en `~/an5_pruebas/`.

## 1. Objetivo

Evaluar la teleoperación del AN5 con el Novint Falcon en una tarea de pick and place:
el robot toma un objeto en una posición de origen, lo traslada por teleoperación y lo
deposita en una posición de destino. Se mide de forma **cuantitativa** (tiempo,
precisión, tasa de éxito) y **cualitativa** (usabilidad SUS, carga de trabajo NASA-TLX).

## 2. Entorno de pruebas

- **Objeto:** cubo de 30-40 mm (madera o impresión 3D), siempre el mismo.
- **Marcas:** 3 orígenes (O1-O3) y 3 destinos (D1-D3) dentro de la caja de seguridad
  (40 × 40 cm centrada frente al robot), marcadas en la mesa con cinta: una cruz para el
  centro y un cuadrado del tamaño del objeto para el destino.
- **Registro de las marcas (una vez, con el robot):** llevar la punta, con la pinza
  abierta, justo a la altura de agarre sobre cada cruz y ejecutar
  ```bash
  ros2 run an5_trials registrar_marca O1     # luego O2, O3, D1, D2, D3
  ```
  Quedan en `~/an5_pruebas/marcas.yaml` (mm, marco de la base, el mismo con el que se
  miden los errores). Editar ahí la lista `pares` si se quieren otros pares origen→destino
  (por defecto O1→D3, O2→D2, O3→D1: tres distancias y direcciones distintas).
- **Posición inicial del robot:** la misma en cada intento (pose de reposo sobre el
  centro de la caja), y el mango del Falcon en reposo.

## 3. Participantes y diseño

- 6-10 participantes; registrar edad, experiencia previa con robots / videojuegos /
  dispositivos hápticos (hoja aparte, sin datos personales en los CSV: usar P01, P02…).
- Consentimiento informado y explicación de la seguridad (paro de emergencia).
- **Familiarización:** 5 min libres con el Falcon (sin registrar), explicando los modos
  (FORWARD, CENTER, PLUS, MINUS).
- **Bloque de medición:** 3 repeticiones de cada par → 9 intentos por participante.
- **Opcional (comparación):** el mismo bloque con otra interfaz (mando Xbox o sliders),
  contrabalanceando el orden entre participantes (la mitad empieza con cada interfaz).
  `trial_cli` pregunta la interfaz y se guarda en la columna `interfaz`.

## 4. Ejecución de cada sesión

1. Arranque normal (`real.launch.py` incluye `trial_logger`; Unity en Ejec. Real).
2. En otra terminal:
   ```bash
   cd AN5_Control_Haptico/ros2_ws
   source /opt/ros/jazzy/setup.bash && source install/setup.bash
   ros2 run an5_trials trial_cli
   ```
3. Para cada intento: colocar el objeto en el origen, robot en la pose inicial, pinza
   abierta → **ENTER** (empieza) → el participante realiza la tarea → al soltar el objeto,
   **ENTER** (termina) → `e` éxito / `f` fallo / `c` cancelar (no cuenta, p. ej. por un
   fallo técnico) + nota opcional.
4. **Criterio de éxito:** el objeto queda apoyado y dentro del cuadrado de destino, sin
   caídas. Además el análisis exige que el error XY de la punta al soltar sea ≤ 15 mm
   (parámetro `success_tolerance_mm` de `trial_logger`).
5. Opcional: grabar la sesión completa para análisis técnico
   `ros2 bag record -o sesion_P01 /servo_target /current_joint_position /falcon/position /gripper/closed /trial/event`.
6. Al terminar el bloque: cuestionarios SUS y NASA-TLX (sección 6).

## 5. Métricas cuantitativas

Calculadas automáticamente por `trial_logger` en `~/an5_pruebas/resultados.csv`
(una fila por intento) y `~/an5_pruebas/muestras/*.csv` (trayectoria de la punta):

| Métrica | Definición |
|---|---|
| `t_ejecucion_s` | **Tiempo de ejecución**: primer movimiento de la punta → liberación del objeto |
| `t_reaccion_s` | Inicio → primer movimiento (> 2 mm) |
| `t_agarre_s`, `t_transporte_s` | Inicio → cierre de la pinza; cierre → apertura |
| `err_destino_xy_mm` | **Precisión**: distancia horizontal entre la punta al soltar y la marca de destino |
| `err_destino_z_mm`, `err_destino_3d_mm` | Error vertical y total |
| `err_origen_xy_mm` | Precisión del agarre respecto a la marca de origen |
| `exito_tolerancia` + `resultado_declarado` | **Tasa de éxito** (ambos deben ser positivos) |
| `longitud_trayectoria_mm`, `vel_media_mm_s` | Eficiencia del recorrido |
| `n_cierres_pinza` | Reintentos de agarre (> 1 indica correcciones) |

## 6. Evaluación cualitativa

- **SUS** (System Usability Scale): 10 afirmaciones, escala 1 (muy en desacuerdo) a 5
  (muy de acuerdo). Usar la versión en español validada. Respuestas en
  `~/an5_pruebas/sus.csv` (columnas `participante,q1..q10`).
- **NASA-TLX** (versión raw): 6 subescalas de 0 a 100 (exigencia mental, física,
  temporal, rendimiento —0 = perfecto—, esfuerzo, frustración). Respuestas en
  `~/an5_pruebas/nasa_tlx.csv` (`participante,mental,fisica,temporal,rendimiento,esfuerzo,frustracion`).
- Preguntas abiertas: qué fue lo más difícil, qué cambiarían, si el control les pareció
  intuitivo (anotar en una hoja aparte).

Las plantillas se copian solas a `~/an5_pruebas/` la primera vez que se ejecuta
`cuestionarios` (contienen una fila de EJEMPLO que hay que borrar).

## 7. Análisis

```bash
ros2 run an5_trials analizar_pruebas    # -> ~/an5_pruebas/analisis/resumen.md, gráficas
ros2 run an5_trials cuestionarios       # -> ~/an5_pruebas/analisis/cuestionarios.md
```

- `resumen.md`: tablas por interfaz, participante y par (media ± DE, tasa de éxito),
  listas para el documento.
- `curva_aprendizaje.png`: tiempo y error por número de intento (efecto de aprendizaje).
- `metricas_por_interfaz.png`: diagramas de caja de tiempo y error.
- `trayectoria_*.png`: vista superior de cada intento con las marcas.
- Si hay dos interfaces, comparar con una prueba de Wilcoxon pareada por participante
  (muestras pequeñas, sin suponer normalidad) sobre la media de cada participante.

## 8. Validez y amenazas

- Aprendizaje: el orden fijo de los pares se repite 3 veces; la curva de aprendizaje lo
  hace visible. Con dos interfaces, contrabalancear el orden.
- La precisión se mide con la pose de la punta que reporta el controlador al soltar;
  si se quiere la posición real del objeto, fotografiar el destino desde arriba con una
  regla y medir el desplazamiento del centro del cubo.
- Registrar en `nota` cualquier incidencia técnica (cortes, paradas por seguridad) y
  cancelar (`c`) los intentos afectados por fallos del sistema, no del operador.
