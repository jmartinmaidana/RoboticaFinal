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

`scripts/plot_metrics.py` genera las figuras en `figuras/` a partir de los CSV
de `volume/Experimentos/`. Los nombres previstos son:

- `cinematica_cmd_vs_real.pdf` (E1: consignas vs velocidades medidas)
- `odom_vs_gt.pdf` (E1: trayectoria y error, figura combinada)
- `odom_vs_gt_trayectoria.pdf`, `odom_vs_gt_error.pdf` (E1: versiones separadas)
- `control_K_trayectorias.pdf`, `control_K_rmse.pdf` (E2: barrido de K)
- `control_K06_comandos.pdf` (E2: comandos de la configuración elegida)
- `control_trayectoria.pdf`, `control_error.pdf` (E2: corrida final 2x2)
- `control_velocidades.pdf` (E2: comandos del caso base/mejor caso)
- `ekf_vs_odom_vs_gt.pdf`, `ekf_error.pdf`, `ekf_covarianza.pdf` (E3)
- `final_trayectoria.pdf`, `final_comandos.pdf`, `final_error.pdf` (E3b)

Las capturas de RViz se guardan a mano en `figuras/rviz_cov_*.png`.

El script también escribe `metricas/barrido_K.csv` (una fila por corrida del
barrido, con RMSE de $x$, $y$, posición y orientación, error al objetivo activo,
error de pose final al origen y duración de la ventana activa) y
`metricas/metrics.json`
(resumen de E1, E2 final, E3 y E3b). Esos archivos son la fuente para completar
las tablas `tab:barridoK`, `tab:ekf` y `tab:final`.

Para E1 el script recorta automáticamente la ventana con comandos no nulos
(actualmente $t=42.9$ a $65.85$ s) y usa la velocidad odométrica de los encoders
para la figura de consignas. El twist de ground truth no se usa para velocidad
porque no resultó consistente; la pose GT sí se usa para el error de odometría.

## Placeholders

En `informe.tex`:

- `\pendiente{...}` marca un dato faltante en rojo. Buscar `\pendiente` y
  reemplazar por el valor o el texto definitivo.
- `\placeholderfig{label}{descripción}{caption}` dibuja un recuadro rojo.
  Cuando exista la figura, reemplazar el bloque por:

  ```latex
  \begin{figure}[htbp]
    \centering
    \includegraphics[width=0.8\linewidth]{figuras/NOMBRE.pdf}
    \caption{...}
    \label{fig:...}
  \end{figure}
  ```

## Checklist de datos faltantes

- [ ] Autor, email, institución y fecha de entrega.
- [x] E1: CSV de consignas de velocidad y de odometría vs GT; figuras y métricas.
- [x] E2: 11 corridas del barrido 1x1; tabla de RMSE y figuras.
- [ ] E2: corrida final 2x2 con las constantes elegidas.
- [ ] E3: movimiento manual, EKF vs odometría vs GT, covarianza y métricas.
- [ ] E3b: corrida final EKF + lazo cerrado, comandos, errores y capturas de RViz.
- [ ] Tablas `tab:barridoK`, `tab:ekf` y `tab:final` completas.
- [ ] Referencias revisadas y completas.
- [ ] Excluir `Carpeta a entregar/` de la entrega.

## Estructura de datos

```
volume/Experimentos/
  E1_velocidades/state.csv
  E2_final_odom/state.csv
  E3_ekf_manual/state.csv
  E3b_final_ekf/state.csv
  E3b_final_ekf/poses_vs_goal_ekf.csv
  sweep_1x1/KX0.4_KY0.4_KTH3.0_L0.1/state.csv
  ...
```

El CSV de `state_logger.py` tiene una fila por muestra con tiempo, comando,
goal, odometría, ground-truth, pose del EKF y covarianza. Es la fuente principal
de las figuras.
