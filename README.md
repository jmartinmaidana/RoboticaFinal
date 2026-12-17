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

## Launches

```bash
# Ejercicio 2 (control con odometría, cuadrado 2 m):
ros2 launch lazo_cerrado lazo_cerrado.launch.py \
  KX:=0.4 KY:=0.4 KTH:=3.0 lookahead:=0.1 feedback_source:=odometry

# Barrido de K (cuadrado 1x1, 200 s):
ros2 launch lazo_cerrado lazo_cerrado_1x1.launch.py \
  KX:=0.4 KY:=0.4 KTH:=3.0 lookahead:=0.1 \
  path:=/root/ros2_ws/src/robotica/Experimentos/sweep_1x1/KX0.4_KY0.4_KTH3.0_L0.1/poses_vs_goal.csv

# Corrida final 2x2 con odometría (E2): usar lazo_cerrado.launch.py y
# guardar el CSV con state_logger.py en E2_final_odom/state.csv.

# Ejercicio 3 (EKF):
ros2 launch robmovil_ekf robmovil_ekf.launch.py

# Cierre del Ejercicio 3 (punto 3.5): EKF + lazo cerrado, cuadrado 2 m
# (internamente E3b):
ros2 launch robmovil_ekf robmovil_ekf_lazocerrado.launch.py \
  KX:=0.4 KY:=0.4 KTH:=3.0 lookahead:=0.1 feedback_source:=ekf \
  path:=/root/ros2_ws/src/robotica/Experimentos/E3b_final_ekf/poses_vs_goal_ekf.csv
```

## Experimentos

Los scripts están en `volume/Experimentos/scripts/` (visibles desde el contenedor):

```bash
# Logger de estado (poses, twists y covarianza):
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/state_logger.py \
  --out /root/ros2_ws/src/robotica/Experimentos/E1_velocidades/state.csv
# Cambiar --out según la corrida: E2_final_odom, E3_ekf_manual, E3b_final_ekf
# o sweep_1x1/<carpeta>/state.csv.

# Secuencias de velocidad para E1 (cinemática) o E3 (EKF manual):
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/run_cmd_sequence.py \
  --sequence velocidades --ros-args -p use_sim_time:=true

# Barrido E2 1x1 (11 corridas). Reinicia CoppeliaSim automáticamente:
bash /root/ros2_ws/src/robotica/Experimentos/scripts/run_sweep_1x1.sh

# Para probar una sola corrida (ej. caso base) usar ONLY:
ONLY=KX0.4_KY0.4_KTH3.0_L0.1 \
  bash /root/ros2_ws/src/robotica/Experimentos/scripts/run_sweep_1x1.sh

# El script usa DURATION=215 s por defecto y AUTO_RESET=1. Para volver al
# reset manual: AUTO_RESET=0 PAUSE=1 bash ...run_sweep_1x1.sh
# El reset usa la API remota ZMQ de CoppeliaSim en 127.0.0.1:23000.
```

Para generar figuras y métricas desde el host:

```bash
python3 Informe/scripts/plot_metrics.py
```

## Informe

El informe está en `Informe/informe.tex` y se compila en Overleaf (pdfLaTeX +
BibTeX). Ver `Informe/README.md` para los pasos, la lista de figuras pendientes
y la checklist de datos faltantes.

## Pendientes

- [x] E1: datos, figuras y sección del informe.
- [ ] Correr E2 (barrido 1x1 y final 2x2), E3 y E3b; guardar los CSV en `volume/Experimentos/`.
- [x] Completar la tabla de barrido de K y las métricas.
- [ ] Generar las figuras restantes con `plot_metrics.py` y reemplazar los `\placeholderfig`.
- [ ] Agregar las capturas de RViz con el elipsoide de covarianza.
- [ ] Completar autor, email y fecha en `Informe/informe.tex`.
- [ ] Revisar y completar las referencias.
- [ ] Excluir `Carpeta a entregar/` del zip final.
