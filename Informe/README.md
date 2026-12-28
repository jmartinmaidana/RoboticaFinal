# Informe — instrucciones de compilación

El documento fuente es `informe.tex`. Se compila con **pdfLaTeX + BibTeX**.
El host no tiene una distribución de TeX instalada, por lo que se recomienda
Overleaf.

## Overleaf

1. Crear un proyecto vacío en Overleaf.
2. Subir `informe.tex`, `referencias.bib` y la carpeta `figuras/`.
3. Configurar el compilador en **pdfLaTeX** y el documento principal en
   `informe.tex`.
4. Compilar (pdfLaTeX → BibTeX → pdfLaTeX → pdfLaTeX).

## Figuras

`scripts/plot_metrics.py` genera las figuras E1, E2, E3 y E4 en `figuras/` a
partir de los CSV de `volume/Experimentos/`:

- E1: `cinematica_cmd_vs_real.pdf`, `odom_vs_gt.pdf`,
  `odom_vs_gt_trayectoria.pdf` y `odom_vs_gt_error.pdf`.
- E2: `e2_trayectorias.pdf`, `e2_velocidades_comandadas.pdf` y
  `e2_barrido_angular_trayectorias.pdf`.
- E3: `e3_trayectoria.pdf`, `e3_pose_tiempo.pdf` y `e3_errores.pdf`.
- E4: `e4_trayectoria.pdf`, `e4_errores.pdf` y `e4_covarianza.pdf`.

El script escribe `metricas/metrics.json` con el resumen E1 (ventana de
comandos no nulos, error de posición, errores por eje y orientación, y
segmentos de comando), E2 (configuración, Lookahead, ventana activa, duración,
error transversal y cierre de cada corrida, además de la organización en
barridos lineal y angular), E3 (ventana activa, recorrido, comandos medios, errores de
posición y orientación de odometría y EKF, y mejora porcentual) y E4 (ventana activa,
recorrido, error transversal contra la trayectoria deseada, errores de
odometría y EKF contra ground truth, covarianza de posición, mejora porcentual
y línea de base E2 con odometría). Es la fuente de las métricas de la Sección 2,
de los datos auxiliares de E2 en la Sección 3, de los resultados de E3 en la
Sección 4 y de los resultados de E4 en la Sección 5.

Para E1 el script recorta automáticamente la ventana con comandos no nulos
(actualmente $t=42.9$ a $65.85$ s) y usa la velocidad odométrica de los encoders
para la figura de consignas. El twist de ground truth no se usa para velocidad
porque no resultó consistente; la pose GT sí se usa para el error de odometría.

Para E2 recorta automáticamente desde el primer hasta el último comando no nulo.
El barrido lineal con `KTH=2.5` fijo compara `KX=KY=0.4`, `0.5`, `0.7` y `0.9`:
`E2_K04_K04_KTH25` entre $t=0.30$ y $191.75$ s, `E2_K05_K05_KTH25` entre
$t=0.95$ y $153.60$ s, `E2_K07_K07_KTH25` entre $t=1.15$ y $110.15$ s, y
`E2_K09_K09_KTH25` entre $t=1.05$ y $86.25$ s. El RMSE transversal es de 4.75,
5.40, 6.26 y 7.10 cm, respectivamente; se selecciona `KX=KY=0.4` por menor RMSE.

El barrido angular con `KX=KY=0.4` fijo compara `KTH=1.5`, `2.5`, `3.0` y `4.0`:
`E2_K04_K04_KTH15` entre $t=0.40$ y $189.85$ s, `E2_K04_K04_KTH25` entre
$t=0.30$ y $191.75$ s, `E2_K04_K04_KTH30` entre $t=0.05$ y $190.00$ s, y
`E2_K04_K04_KTH40` entre $t=0.40$ y $189.85$ s. El error angular absoluto
respecto de la orientación deseada tiene RMSE de 3.53°, 3.75°, 3.59° y 3.93°
—con máximos de 25.30°, 24.97°, 27.42° y 27.46°—, mientras que el RMSE
transversal es de 4.93, 4.75, 4.64 y 5.11 cm, respectivamente. `KTH=1.5`
minimiza el RMSE, el valor medio y el error final angular; `KTH=2.5` el máximo
angular; y `KTH=3.0` el RMSE transversal, con un RMSE angular a sólo 0.06° del
mínimo. Se adopta `KTH=3.0` como compromiso para priorizar el seguimiento
geométrico sin alejarse del mínimo angular. Esa corrida es la base emparejada
para E4, con máximo de 11.34 cm, error transversal final de 7.92 cm y cierre de
20.59 cm desde el origen. El centrado en el lazo es la odometría; ground truth
se usa sólo para evaluar el seguimiento real. La guía de reproducción para el
examinador está en `volume/Experimentos/README.md`.

Para E3 recorta automáticamente la ventana con comandos no nulos:
`E3_secuencia_abierta` entre $t=5.10$ y $115.10$ s (110.0 s), con un recorrido
real de 19.52 m. La corrida usa la secuencia reproducible `e3_localizacion`
de `run_cmd_sequence.py`, que publica velocidades constantes en lazo abierto
sin controlador y compara odometría y EKF contra ground truth. El EKF reduce el
RMSE de posición de 6.45 cm a 2.00 cm (69.0 %) y el error final de 11.77 cm a
1.31 cm (88.9 %); el RMSE angular baja de 1.39 a 0.40 grados (71.1 %). Se
conserva `E3_manual` como corrida histórica.

Para E4 recorta la ventana activa de `E4_ekf_K04_KTH30` entre $t=0.80$ y
$192.00$ s (191.20 s) y usa únicamente las filas con comandos no nulos para las
métricas y figuras. La retroalimentación del controlador es el EKF, con
`KX=KY=0.4`, `KTH=3.0` y Lookahead de 0.1 m; ground truth se usa sólo para
evaluar. El error transversal se calcula como la distancia de la pose real al
perímetro del cuadrado deseado. En la corrida guardada el RMSE transversal es de
3.80 cm (máximo 8.42 cm), frente a 4.64 cm (máximo 11.34 cm) de la línea de base
`E2_K04_K04_KTH30`; la odometría tiene un RMSE de posición de 8.94 cm y el EKF
de 5.78 cm (reducción de 35.3 %), mientras que el RMSE angular baja de 3.91° a
1.33° (reducción de 65.9 %). La covarianza de posición tiene un semieje mayor
mediano de 12.9 cm, máximo de 131.9 cm a los 94.8 s desde el inicio y final de
15.6 cm; el CSV de E4 incluye `cov_xx`, `cov_xy`, `cov_yy` y `cov_tt`.

## Placeholders

En `informe.tex`, `\pendiente{...}` marca un dato faltante en rojo (por ejemplo,
autor, email y fecha). Buscar `\pendiente` y reemplazar por el valor o el texto
definitivo.

## Checklist de datos faltantes

- [x] E1: CSV de consignas de velocidad y de odometría vs GT; figuras y métricas.
- [x] E2: barridos lineal y angular secuenciales (siete corridas; `K04/KTH25` compartida entre ambos), figuras, métricas y Sección 3.
- [x] E3: corrida en lazo abierto de localización, figuras, métricas y sección EKF.
- [x] E4: corrida de lazo cerrado con EKF, figuras, métricas y Sección 5.
- [x] Guía de reproducción en `volume/Experimentos/README.md`.
- [ ] Completar autor, email, institución y fecha de entrega.
- [x] Conclusiones generales redactadas a partir de los resultados E1–E4.
- [x] Referencias revisadas; todas las citas del informe tienen entrada en `referencias.bib`.
- [ ] Excluir `Carpeta a entregar/` de la entrega.

## Estructura de datos

```
volume/Experimentos/
  README.md
  E1_velocidades/state.csv
  E2_K04_K04_KTH15/
    state.csv
    poses_vs_goal.csv
  E2_K04_K04_KTH25/
    state.csv
    poses_vs_goal.csv
  E2_K04_K04_KTH30/
    state.csv
    poses_vs_goal.csv
  E2_K04_K04_KTH40/
    state.csv
    poses_vs_goal.csv
  E2_K05_K05_KTH25/
    state.csv
    poses_vs_goal.csv
  E2_K07_K07_KTH25/
    state.csv
    poses_vs_goal.csv
  E2_K09_K09_KTH25/
    state.csv
    poses_vs_goal.csv
  E3_manual/state.csv
  E3_secuencia_abierta/state.csv
  E4_ekf_K04_KTH30/
    state.csv
    poses_vs_goal_ekf.csv
  E4_ekf_K05_KTH25/
    state.csv
    poses_vs_goal_ekf.csv
    e4_rviz_*.png
  scripts/
    run_cmd_sequence.py
    state_logger.py
```

El CSV de `state_logger.py` tiene una fila por muestra (tiempo, comando, goal,
odometría, ground truth y, cuando existe, EKF) y es la fuente de las figuras y
métricas. El `poses_vs_goal.csv` del controlador conserva el registro directo de
poses reales y objetivos activos para auditar los datos de E2.
