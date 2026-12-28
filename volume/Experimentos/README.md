# Guía de reproducción de experimentos

Esta guía permite reproducir manualmente los datos, las métricas y las figuras
del informe. Todos los comandos se ejecutan dentro del contenedor
`ros2_robotica`, salvo la regeneración de figuras en el host.

## Contenido

Datos utilizados por el informe:

- `E1_velocidades/state.csv`: lazo abierto con consignas de velocidad.
- Barrido lineal de E2 con `KTH=2.5`: `E2_K04_K04_KTH25/`,
  `E2_K05_K05_KTH25/`, `E2_K07_K07_KTH25/` y `E2_K09_K09_KTH25/`, con
  `KX=KY` igual a `0.4`, `0.5`, `0.7` y `0.9`.
- Barrido angular de E2 con `KX=KY=0.4`: `E2_K04_K04_KTH15/`,
  `E2_K04_K04_KTH25/`, `E2_K04_K04_KTH30/` y `E2_K04_K04_KTH40/`, con
  `KTH` igual a `1.5`, `2.5`, `3.0` y `4.0`. La corrida
  `E2_K04_K04_KTH30` es además la base emparejada para comparar con el EKF.
- `E3_secuencia_abierta/state.csv`: localización en lazo abierto con la
  secuencia reproducible `e3_localizacion`.
- `E4_ekf_K04_KTH30/{state.csv,poses_vs_goal_ekf.csv}`: lazo cerrado con
  retroalimentación del EKF y `KX=KY=0.4`, `KTH=3.0`.

Datos históricos conservados, no necesarios para reproducir las figuras y
tablas actuales: `E2_K05_K05_KTH15/`, `E2_K05_K05_KTH40/`,
`E3_manual/state.csv` y `E4_ekf_K05_KTH25/`.

Herramientas:

- `scripts/state_logger.py`: registra comandos, objetivo, odometría, ground
  truth, salida del EKF y covarianza (`cov_xx`, `cov_xy`, `cov_yy`, `cov_tt`)
  cuando existe.
- `scripts/run_cmd_sequence.py`: publica las secuencias de velocidad de lazo
  abierto en `/robot/cmd_vel`.

Los CSV son la fuente de las figuras y de `Informe/metricas/metrics.json`.
El campo `t` está en segundos de simulación; las poses se expresan en `odom`
(metro y radián).

## Entorno

1. Levantar el contenedor y abrir una terminal (desde la raíz del repositorio
   en el host):

   ```bash
   bash start-docker.sh start
   bash start-docker.sh open
   ```

2. En cada terminal del contenedor, antes de lanzar nodos:

   ```bash
   source /opt/ros/humble/setup.bash
   source /root/ros2_ws/install/setup.bash
   export ROS_DOMAIN_ID=12
   export ROS_LOCALHOST_ONLY=1
   ```

   Si el workspace todavía no está compilado, ejecutar
   `cd /root/ros2_ws && colcon build`, recargar el `setup.bash` y repetir.

3. Abrir CoppeliaSim con la escena del trabajo:

   ```bash
   /opt/CoppeliaSim_Edu_V4_7_0_rev2_Ubuntu20_04/coppeliaSim.sh \
     /root/ros2_ws/src/robotica/ArchivosCoppeliaRviz/omni_ekf.ttt &
   ```

   Mantener `ROS_DOMAIN_ID=12` y `ROS_LOCALHOST_ONLY=1` en la terminal desde
   la que se inicia CoppeliaSim. Los tópicos de simulación (`/clock`, odometría
   y ground truth) sólo publican mientras la simulación está en ejecución.

Para cada repetición se recomienda detener la simulación y reiniciar la escena
antes de comenzar. El registrador puede iniciarse con la simulación detenida;
en los experimentos con controlador, pulsar Play antes de lanzarlo. En las
corridas con EKF, esperar el mensaje `Creating map` antes de iniciar el
registrador y la secuencia o el controlador.

## Visualización opcional en RViz

Abrir RViz o el archivo `ArchivosCoppeliaRviz/tpfinal.rviz` y verificar:

- `Global Options` → `Fixed Frame`: `odom`;
- desactivar `RobotModel` (falta el URDF) y los displays que no correspondan;
- agregar `Odometry` sobre `/robot/ground_truth` y `/robot/odometry`;
- agregar `Pose` sobre `/goal_pose`;
- agregar `Path` sobre `/ground_truth/target_path` con durabilidad
  `Transient Local` y confiabilidad `Reliable`.

Para la corrida con EKF puede usarse `ArchivosCoppeliaRviz/e4_ekf.rviz`, que
activa la pose estimada, el ground truth, el objetivo y la trayectoria deseada.

## 1. Lazo abierto (E1)

Este experimento no usa el controlador: publica una secuencia de comandos de
velocidad de 25 s con tramos activos y pausas. El nodo de odometría es necesario
para traducir `/robot/cmd_vel` a las consignas de las cuatro ruedas y estimar la
pose; sin él los comandos no llegan a los actuadores. Con la escena reiniciada y
detenida, iniciar en tres terminales:

```bash
# Terminal A: registrador de estado
OUT=/tmp/e1_vel
mkdir -p "$OUT"
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/state_logger.py \
  --out "$OUT/state.csv"

# Terminal B: odometría
ros2 run ejercicio_1 pioneer_odometry_node \
  --ros-args -p use_sim_time:=true

# Terminal C: secuencia de comandos
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/run_cmd_sequence.py \
  --sequence velocidades --ros-args -p use_sim_time:=true
```

Pulsar Play en CoppeliaSim. La secuencia termina publicando un comando nulo y
se cierra sola. Esperar unos segundos, detener la simulación y cerrar el
registrador con Ctrl-C. La ventana activa quedó entre `42.9` y `65.85 s`.

## 2. Seguimiento de trayectoria con odometría (E2)

Se realiza un ajuste secuencial de un factor a la vez sobre el cuadrado de 2 m
de lado con `goal_selection=PURSUIT_BASED`, `lookahead=0.1` y
retroalimentación por odometría. Primero se barren las constantes lineales con
`KTH=2.5` fijo:

| Corrida | `KX` | `KY` | `KTH` |
|---|---|---|---|
| `E2_K04_K04_KTH25` | 0.4 | 0.4 | 2.5 |
| `E2_K05_K05_KTH25` | 0.5 | 0.5 | 2.5 |
| `E2_K07_K07_KTH25` | 0.7 | 0.7 | 2.5 |
| `E2_K09_K09_KTH25` | 0.9 | 0.9 | 2.5 |

Luego, con `KX=KY=0.4` fijo, se barren las constantes angulares:

| Corrida | `KX` | `KY` | `KTH` |
|---|---|---|---|
| `E2_K04_K04_KTH15` | 0.4 | 0.4 | 1.5 |
| `E2_K04_K04_KTH25` | 0.4 | 0.4 | 2.5 |
| `E2_K04_K04_KTH30` | 0.4 | 0.4 | 3.0 |
| `E2_K04_K04_KTH40` | 0.4 | 0.4 | 4.0 |

La corrida `E2_K04_K04_KTH25` se usa en ambos barridos y
`E2_K04_K04_KTH30` es la configuración adoptada para E4.

Reiniciar la escena. Iniciar el registrador en la Terminal A, pulsar Play y
lanzar el controlador en la Terminal B. El `TrajectoryFollower` espera a que el
tiempo de simulación sea distinto de cero, por lo que no debe lanzarse antes
del Play.

```bash
# Terminal A: registrador
OUT=/tmp/e2_k04_kth25
mkdir -p "$OUT"
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/state_logger.py \
  --out "$OUT/state.csv"

# Pulsar Play en CoppeliaSim

# Terminal B: controlador, generador de trayectoria y odometría
ros2 launch lazo_cerrado lazo_cerrado.launch.py \
  KX:=0.4 KY:=0.4 KTH:=2.5 lookahead:=0.1 feedback_source:=odometry \
  path:="$OUT/poses_vs_goal.csv"
```

El controlador se detiene cuando se cumple la condición de parada y la
odometría está a menos de `0.3 m` del último waypoint. Dejar avanzar la
simulación unos 5 s con el robot detenido para registrar la pose final, luego
detener la simulación y cerrar el logger y el controlador con Ctrl-C.

Para las demás corridas repetir el procedimiento con un directorio nuevo y
cambiar los parámetros según las dos tablas anteriores. El controlador escribe
`poses_vs_goal.csv` y el registrador `state.csv`.

El análisis recorta automáticamente la ventana con comandos no nulos. Las
ventanas activas guardadas son `0.05–190.00 s` (`E2_K04_K04_KTH30`),
`0.30–191.75 s` (`E2_K04_K04_KTH25`), `0.40–189.85 s` (`E2_K04_K04_KTH15` y
`E2_K04_K04_KTH40`), `0.95–153.60 s` (`E2_K05_K05_KTH25`),
`1.15–110.15 s` (`E2_K07_K07_KTH25`) y `1.05–86.25 s` (`E2_K09_K09_KTH25`).
La condición de parada no exige posición exacta en el origen; por eso el
informe reporta el cierre con la pose real (GT), la odometría y la evolución
posterior a la detención.

## 3. Localización en lazo abierto con EKF (E3)

E3 evalúa el estimador sin controlador ni trayectoria deseada. La secuencia
`e3_localizacion` aplica velocidades constantes por tramo durante 110 s activos,
incluyendo cuatro vueltas a un contorno en forma de L —un cuadrado de 1,2 m de
lado con un cuadrante de 0,6 m recortado— y giros en el lugar. Se comparan la
pose odométrica y la del EKF contra ground truth.

Reiniciar la escena y dejarla detenida. Lanzar el stack del EKF en la Terminal
A:

```bash
ros2 launch robmovil_ekf robmovil_ekf.launch.py
```

Pulsar Play y esperar `Creating map` (la primera lectura válida de landmarks
inicializa el mapa en el origen). Luego iniciar el registrador en la Terminal B
y la secuencia en la Terminal C:

```bash
# Terminal B: registrador
OUT=/tmp/e3_secuencia
mkdir -p "$OUT"
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/state_logger.py \
  --out "$OUT/state.csv" --ros-args -p use_sim_time:=true

# Terminal C: secuencia de velocidades constantes
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/run_cmd_sequence.py \
  --sequence e3_localizacion --ros-args -p use_sim_time:=true
```

La secuencia termina publicando un comando nulo y se cierra sola. Esperar unos
segundos, detener la simulación con Stop y cerrar el registrador y el stack con
Ctrl-C. La ventana activa guardada va de `5.10` a `115.10 s` (`110.0 s`), con un
recorrido real de `19.52 m`.

## 4. Seguimiento a lazo cerrado con EKF (E4)

E4 reemplaza la retroalimentación odométrica por la pose estimada por el EKF
(`feedback_source:=ekf`) sobre el mismo cuadrado, con las constantes
adoptadas en los barridos de E2: `KX=KY=0.4`, `KTH=3.0` y
`lookahead=0.1`. Se usa `start_odometry:=false` porque el stack del EKF ya
publica la transformación y la odometría necesarias.

Reiniciar la escena y dejarla detenida. Lanzar el stack del EKF en la Terminal
A:

```bash
ros2 launch robmovil_ekf robmovil_ekf.launch.py
```

Pulsar Play y esperar `Creating map`. En la Terminal B iniciar el registrador y
en la Terminal C, ya con la simulación en ejecución, lanzar el controlador:

```bash
# Terminal B: registrador
OUT=/tmp/e4_ekf
mkdir -p "$OUT"
python3 /root/ros2_ws/src/robotica/Experimentos/scripts/state_logger.py \
  --out "$OUT/state.csv"

# Terminal C: controlador con retroalimentación del EKF
ros2 launch lazo_cerrado lazo_cerrado.launch.py \
  start_odometry:=false feedback_source:=ekf \
  KX:=0.4 KY:=0.4 KTH:=3.0 lookahead:=0.1 \
  path:="$OUT/poses_vs_goal_ekf.csv"
```

Dejar que el robot complete el recorrido y que el controlador detenga el
movimiento; registrar unos segundos adicionales antes de detener la simulación
y cerrar el logger, el controlador y el stack del EKF con Ctrl-C. La ventana
activa guardada va de `0.80` a `192.00 s` (`191.20 s`). La condición de parada
detuvo el robot a `29.7 cm` del origen según ground truth (la última estimación
del EKF quedó a `30.1 cm`), dentro del umbral de `0.3 m` de la condición de
parada.

## Regenerar métricas y figuras

Desde la raíz del repositorio en el host (requiere Python 3 con NumPy y
Matplotlib):

```bash
python3 Informe/scripts/plot_metrics.py
```

El script lee las corridas guardadas en `volume/Experimentos/` y escribe:

- `Informe/metricas/metrics.json` con las métricas de las cuatro etapas;
- en `Informe/figuras/`: las figuras de E1 (`cinematica_cmd_vs_real.pdf`,
  `odom_vs_gt.pdf`, `odom_vs_gt_trayectoria.pdf`, `odom_vs_gt_error.pdf`), E2
  (`e2_trayectorias.pdf`, `e2_velocidades_comandadas.pdf`,
  `e2_barrido_angular_trayectorias.pdf`), E3
  (`e3_trayectoria.pdf`, `e3_pose_tiempo.pdf`, `e3_errores.pdf`) y E4
  (`e4_trayectoria.pdf`, `e4_errores.pdf`, `e4_covarianza.pdf`).

Para regenerar desde una repetición guardada en `/tmp`, copiar los CSV a una
estructura equivalente y pasar `--data-dir`, `--fig-dir` y `--metrics-dir`. El
informe se compila en Overleaf con pdfLaTeX y BibTeX (ver
`Informe/README.md`); el host no tiene TeX instalado.

## Notas de interpretación

- La orientación deseada se interpola linealmente entre waypoints y el primer
  waypoint usa `theta=0` en `(0,0)`. Por ello la referencia no coincide
  estrictamente con la dirección opuesta al centro durante todo el movimiento;
  el informe lo documenta como limitación de la referencia y no como error del
  controlador.
- En E3 el robot se mueve en lazo abierto con la secuencia `e3_localizacion` y
  el mapa se inicializa antes de aplicar los comandos; las diferencias entre
  odometría y EKF no dependen del controlador ni de una trayectoria de
  referencia.
- En E4 la condición de parada no exige llegar al origen: la corrida E4 termina
  a `29.7 cm` y la base `E2_K04_K04_KTH30` a `20.6 cm`. El error transversal
  final no es, por sí solo, una medida de la calidad del seguimiento; el
  informe usa el RMSE y el máximo de la ventana activa junto con la distancia
  final al origen.
- La covarianza de posición de E4 presenta picos transitorios (máximo de
  semieje mayor `131.9 cm` a los `94.8 s` desde el inicio del movimiento) y
  luego disminuye; se grafica junto con las elipses para mostrar que no crece
  de forma monótona.
