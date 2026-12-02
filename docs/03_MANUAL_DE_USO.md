# Manual de uso

## Modos de la aplicación
| Modo | Qué pasa |
|---|---|
| **Simulación** | Todo ocurre dentro de Unity. Modo por defecto. |
| **Ejec. Real** | Conectado al robot por ROS 2: comandos y trayectorias. |
| **Espejo** (dentro de Ejec. Real) | El robot real sigue en continuo al simulado. |

## Teleoperación con el Falcon
Mantén un botón: el punto donde lo pulsaste es el **origen**. El desplazamiento del mango desde
ese punto fija la **velocidad**. Al soltar, el robot se detiene.

| Botón (bit) | Modo | Velocidad nominal máxima |
|---|---|---|
| FORWARD (2) | Dirección | 16,7 mm/s |
| CENTER (4) | Precisión | 8,3 mm/s |
| PLUS (1) | Orientación, punta anclada | 5 °/s; inclinación máx. 10° |
| MINUS (8) | Pinza: alterna cerrar/abrir | — |

El mango vuelve solo al centro (resorte virtual). En orientación, un gesto diagonal del mango gira
solo la muñeca 3 (verificar el plano del gesto en tu montaje).

Ejes por defecto (se reemplazan al calibrar): robot X = −Falcon X, robot Y = Falcon Z,
robot Z = Falcon Y.

## Teclado
| Tecla | Función | Dónde |
|---|---|---|
| F8 | Modo Espejo | Ejec. Real |
| F9 | Pinza | siempre |
| F10 | Calibración del Falcon | Ejec. Real |
| W A S D, arrastrar y rueda del ratón | Cámara | vista 3D |
| Flechas, R / F | Mover el cursor sin Falcon | escena de prueba háptica |
| H | Fuerza contra la esfera | escena de prueba háptica |

## Mando Xbox (opcional)
Palanca izquierda: X e Y. Palanca derecha (vertical): Z. Gatillo derecho: velocidad rápida.
Botón superior derecho (RB) sostenido: orientación.

## Calibración del Falcon (F10)
1. Mango al centro cómodo y pulsar un botón.
2. Mover 3–4 cm hacia **+X** del robot (derecha, mirando de la base a la mesa) y pulsar.
3. Igual hacia **+Y** (alejándose de la base).
4. Igual hacia **+Z** (arriba).
5. Recorrer todo el espacio del mango durante 6 s.

Durante la calibración los botones no mueven el robot. Se guarda en
`~/.config/an5/falcon_calibration.yaml`. Desde terminal:
`ros2 service call /falcon/calibrate std_srvs/srv/Trigger`.

## Paneles de la interfaz
- **Principal:** control articular de los seis ejes y lectura cartesiana.
- **Trayectorias:** capturar puntos, mover en cartesiano, cargar, ejecutar y exportar archivos
  (`AN5_workstation/routines/`, una línea por punto: `x,y,z,rx,ry,rz,velocidad,espera`).
- **Monitoreo:** modelo 3D, cámaras y grabación.
- Botón de escena: alterna entre la escena del robot y la **prueba háptica** (sin robot).

## Reglas de seguridad activas
- La punta no sale de una caja sobre la mesa (aprox. 40 × 30 × 35 cm) y no se acerca a menos de
  36 cm de la base. Los valores están en `ToolWorkspaceSafety.cs` y **dependen de tu mesa**.
- El robot real no supera 15 °/s ni 80 °/s² por articulación.
- Si el real se separa más de 5° de la consigna, se detiene (`FAULT`).
- Sin consignas durante 0,5 s sale del modo servo; 1,5 s sin enlace es una falla.
- No se modelan colisiones del brazo completo con objetos o personas.
