# Créditos y componentes de terceros

| Componente | Origen | Licencia declarada |
|---|---|---|
| Scripts originales de la interfaz (los que llevan el encabezado «Autores») | Angel Garzón Sarzosa y Jhoan Simei Sarria, Universidad del Cauca | Sin licencia declarada |
| Aplicación base (interfaz Unity, simulador del controlador, workspace inicial) | [maamunoz/AN5_workstation](https://github.com/maamunoz/AN5_workstation), grupo de la Universidad del Cauca | La parte Unity **no declara licencia**; `ros2_ws` se indica como Apache-2.0 |
| Motor de cinemática inversa (adaptado en `FR5AnalyticIK.cs`) | [Juan-Sebastian-Silva/Robot-Quir-rgico-AN5-](https://github.com/Juan-Sebastian-Silva/Robot-Quir-rgico-AN5-) | Revisar en el repositorio de origen |
| Driver `fr_ros2`, `frhal_msgs`, modelos del robot | Fair Innovation (Fairino) | Apache-2.0 |
| `libnifalcon` (se descarga al instalar; aquí solo va un parche y el firmware que ella incluye se usa al compilar) | [libnifalcon/libnifalcon](https://github.com/libnifalcon/libnifalcon) | BSD |
| RosSharp | Siemens AG | Apache-2.0 |
| URDF Importer | Unity Technologies | Apache-2.0 |
| TextMesh Pro, XR Interaction Toolkit (muestras) | Unity Technologies | Términos de Unity |
| Logotipos y modelos auxiliares (Universidad del Cauca, grupo GA, mesa, accesorios) | Sus respectivos titulares | — |

**Aporte de este trabajo de grado:** integración del Novint Falcon (nodo ROS 2, calibración,
mapeo), flujo ServoJ y modo Espejo con seguimiento sincronizado, restricciones de seguridad,
nodo de la pinza, registro y análisis de pruebas, scripts de red y diagnóstico de comunicación.

**Antes de hacer público este repositorio:** confirmar con los autores de la aplicación base y de
los modelos y logotipos que autorizan su redistribución, y elegir la licencia del código propio.
Mientras no exista un archivo `LICENSE`, el código propio queda con todos los derechos reservados.
