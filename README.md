# TP Final — Robot omnidireccional con EKF

Sistema ROS 2 (Humble) para el modelado cinemático, la odometría, el control
de trayectoria y la localización con EKF de un robot omnidireccional con ruedas
Mecanum simulado en CoppeliaSim.

## Estructura

- `volume/`: workspace ROS 2 con los paquetes de la solución.
- `Informe/`: fuente LaTeX del informe, figuras y scripts de experimentación.
- `Carpeta a entregar/`: material de referencia de otra entrega. **No forma
  parte de la solución** y debe excluirse del zip final.
- `Dockerfile`, `start-docker.sh`: entorno del contenedor `ros2_robotica`.
- `TP Final - Robot Omnidireccional.pdf`: enunciado.
- `Kinematic Model Of Four Mecanum Wheeled Mobile Robot.pdf`: artículo de referencia.

## Paquetes

| Paquete | Función | Ejercicio |
|---|---|---|
| `ejercicio_1` | Modelo cinemático Mecanum y odometría | 1 |
| `imu_laser` | Detección y clustering de landmarks | 3 |
| `robmovil_ekf` | EKF, `/pose`, TF `odom->base_link_ekf` | 3 (incluye 3.5) |
| `lazo_abierto` | Generador de trayectoria y `TrajectoryFollower` | 2 y cierre 3.5 |
| `lazo_cerrado` | Controlador P, pursuit y registro de poses/objetivos | 2 y cierre 3.5 |
| `kfilter` | Librería de filtro de Kalman extendido | 3 |
| `robmovil_msgs` | Mensajes (`Trajectory`, `Landmark`, `MultiEncoderTicks`, etc.) | 1, 3 |

## Puesta en marcha

```bash
# En el host, desde la raíz del repo:
bash start-docker.sh start
bash start-docker.sh open

# Dentro del contenedor:
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=12
export ROS_LOCALHOST_ONLY=1
bash /root/ros2_ws/src/robotica/actualizar_coppelia.sh
source /root/ros2_ws/install/setup.bash
```

En una terminal del contenedor, abrir la escena
`/root/ros2_ws/src/robotica/ArchivosCoppeliaRviz/omni_ekf.ttt` en CoppeliaSim
con las mismas variables `ROS_DOMAIN_ID` y `ROS_LOCALHOST_ONLY`.

## Experimentos

La guía completa para reproducir y verificar los experimentos está en
`volume/Experimentos/README.md` (visible como
`/root/ros2_ws/src/robotica/Experimentos/README.md` dentro del contenedor).
Incluye los scripts, los parámetros de E2, la configuración de RViz y los
comandos para E1, E2, E3 y E4.

Los datos guardados son:

- `volume/Experimentos/E1_velocidades/state.csv`: lazo abierto E1.
- `volume/Experimentos/E2_K04_K04_KTH25/`: lazo cerrado con
  `KX=KY=0.4`, `KTH=2.5` (barrido lineal y punto bajo del barrido angular).
- `volume/Experimentos/E2_K04_K04_KTH15/`, `E2_K04_K04_KTH30/` y
  `E2_K04_K04_KTH40/`: barrido angular con `KX=KY=0.4` y
  `KTH=1.5`, `3.0` y `4.0`; `KTH=3.0` es la base emparejada para E4.
- `volume/Experimentos/E2_K05_K05_KTH25/`: lazo cerrado con
  `KX=KY=0.5`, `KTH=2.5`.
- `volume/Experimentos/E2_K07_K07_KTH25/`: lazo cerrado con
  `KX=KY=0.7`, `KTH=2.5`.
- `volume/Experimentos/E2_K09_K09_KTH25/`: lazo cerrado con
  `KX=KY=0.9`, `KTH=2.5`.
- `volume/Experimentos/E2_K05_K05_KTH15/`: barrido angular histórico con
  `KX=KY=0.5`, `KTH=1.5`.
- `volume/Experimentos/E2_K05_K05_KTH40/`: barrido angular histórico con
  `KX=KY=0.5`, `KTH=4.0`.
- `volume/Experimentos/E3_secuencia_abierta/`: corrida de localización en lazo
  abierto con la secuencia reproducible `e3_localizacion`.
- `volume/Experimentos/E3_manual/`: corrida manual histórica de localización
  EKF vs odometría.
- `volume/Experimentos/E4_ekf_K04_KTH30/`: seguimiento a lazo cerrado con
  retroalimentación del EKF (`KX=KY=0.4`, `KTH=3.0`, `lookahead=0.1`).
- `volume/Experimentos/E4_ekf_K05_KTH25/`: corrida histórica de seguimiento a
  lazo cerrado con retroalimentación del EKF (`KX=KY=0.5`, `KTH=2.5`).

Para regenerar las figuras y métricas de E1–E4 desde el host:

```bash
python3 Informe/scripts/plot_metrics.py
```

## Informe

El informe está en `Informe/informe.tex` y se compila en Overleaf (pdfLaTeX +
BibTeX). Ver `Informe/README.md` para los pasos de compilación, las figuras E1
y la checklist de datos faltantes.

## Pendientes

- [x] E1: datos, figuras y sección del informe.
- [x] E2: barridos secuenciales lineal (`KTH=2.5`) y angular (`KX=KY=0.4`), base K04/KTH30 para E4, figuras y Sección 3.
- [x] E3: corrida de localización en lazo abierto, figuras y sección EKF.
- [x] E4: seguimiento a lazo cerrado con EKF, figuras y Sección 5.
- [x] Guía de reproducción para el examinador en `volume/Experimentos/README.md`.
- [x] Conclusiones generales redactadas a partir de los resultados de los experimentos.
- [ ] Completar autor, email y fecha en `Informe/informe.tex`.
- [x] Referencias revisadas; todas las citas tienen entrada en la bibliografía.
- [ ] Excluir `Carpeta a entregar/` del zip final.
