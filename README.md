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
| `lazo_cerrado` | Controlador P, pursuit y logger | 2 y cierre 3.5 |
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

En el host, abrir `volume/ArchivosCoppeliaRviz/omni_ekf.ttt` en CoppeliaSim con
las mismas variables `ROS_DOMAIN_ID` y `ROS_LOCALHOST_ONLY`.

## Experimentos

Los scripts están en `volume/Experimentos/scripts/` (visibles desde el contenedor):

```bash
# Logger de estado E1:
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/state_logger.py \
  --out /root/ros2_ws/src/robotica/Experimentos/E1_velocidades/state.csv

# Secuencia de velocidades E1:
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/run_cmd_sequence.py \
  --sequence velocidades --ros-args -p use_sim_time:=true
```

Para generar las figuras y métricas E1 desde el host:

```bash
python3 Informe/scripts/plot_metrics.py
```

## Informe

El informe está en `Informe/informe.tex` y se compila en Overleaf (pdfLaTeX +
BibTeX). Ver `Informe/README.md` para los pasos de compilación, las figuras E1
y la checklist de datos faltantes.

## Pendientes

- [x] E1: datos, figuras y sección del informe.
- [ ] Completar el resto del informe.
- [ ] Completar autor, email y fecha en `Informe/informe.tex`.
- [ ] Revisar y completar las referencias.
- [ ] Excluir `Carpeta a entregar/` del zip final.
