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

`scripts/plot_metrics.py` genera las figuras E1 en `figuras/` a partir de
`volume/Experimentos/E1_velocidades/state.csv`:

- `cinematica_cmd_vs_real.pdf` (consignas vs velocidades medidas)
- `odom_vs_gt.pdf` (trayectoria y error, figura combinada)
- `odom_vs_gt_trayectoria.pdf`, `odom_vs_gt_error.pdf` (versiones separadas)

El script escribe `metricas/metrics.json` con el resumen E1 (ventana de
comandos no nulos, error de posición, errores por eje y orientación, y
segmentos de comando). Es la fuente de las métricas de la Sección 2.

Para E1 el script recorta automáticamente la ventana con comandos no nulos
(actualmente $t=42.9$ a $65.85$ s) y usa la velocidad odométrica de los encoders
para la figura de consignas. El twist de ground truth no se usa para velocidad
porque no resultó consistente; la pose GT sí se usa para el error de odometría.

## Placeholders

En `informe.tex`, `\pendiente{...}` marca un dato faltante en rojo (por ejemplo,
autor, email y fecha). Buscar `\pendiente` y reemplazar por el valor o el texto
definitivo.

## Checklist de datos faltantes

- [x] E1: CSV de consignas de velocidad y de odometría vs GT; figuras y métricas.
- [ ] Completar autor, email, institución y fecha de entrega.
- [ ] Completar el resto del informe.
- [ ] Referencias revisadas y completas.
- [ ] Excluir `Carpeta a entregar/` de la entrega.

## Estructura de datos

```
volume/Experimentos/
  E1_velocidades/state.csv
```

El CSV de `state_logger.py` tiene una fila por muestra (tiempo, comando, goal,
odometría y ground-truth). Para E1 es la fuente de las figuras y métricas.
