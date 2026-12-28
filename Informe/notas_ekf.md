# Notas sobre el EKF: modelos, parámetros e implementación

Este documento explica de manera conceptual el filtro de Kalman extendido (EKF)
implementado para estimar la pose del robot con odometría y landmarks LiDAR.
No es una sección del informe: es material de apoyo para entender qué representa
cada término de las ecuaciones y de dónde sale en el código.

Los archivos principales son:

- `volume/robmovil_ekf/src/localizer_ekf.cpp`
- `volume/robmovil_ekf/src/localizer_ekf.h`
- `volume/robmovil_ekf/src/localizer.cpp`
- `volume/kfilter/src/kalman/kalman/ekfilter_impl.hpp`

Las referencias de línea corresponden al estado actual del repositorio.

---

## 1. Idea general

El EKF mantiene una estimación de la pose del robot y de su incertidumbre. En
cada ciclo alterna dos operaciones:

1. **Predicción:** usa el movimiento informado por la odometría para predecir
   dónde debería estar el robot.
2. **Corrección:** usa las mediciones de landmarks para corregir esa predicción.

El estado es la pose del robot en el marco `odom`:

```text
x = [x, y, θ]ᵀ
```

La estimación no es un único valor: el filtro mantiene una media estimada y una
matriz de covarianza. La media es la pose que se publica; la covarianza indica
cuánta incertidumbre hay en esa pose.

Conceptualmente:

```text
Predicción:  x⁻ = f(x, u)              P⁻ = A P Aᵀ + Q
Corrección:  x⁺ = x⁻ + K (z - h(x⁻))   P⁺ = (I - K H) P⁻
```

Donde:

- `x⁻` es la predicción antes de usar la medición.
- `x⁺` es la estimación después de la corrección.
- `P` es la covarianza de la pose.
- `f` es el modelo de movimiento.
- `h` es el modelo de medición.
- `Q` es la covarianza del ruido de movimiento.
- `R` es la covarianza del ruido de medición.
- `A` y `H` son jacobianos de `f` y `h`, respectivamente.

En el modelo de movimiento el estado en el instante `t` se escribe como una
variable aleatoria:

```text
x_t = f(x_{t-1}, u_t) + w_t
```

El filtro no conoce el valor verdadero de `x_t`; estima su media y su
covarianza. En el código, el vector `x` contiene la media estimada. La
covarianza no se guarda como una matriz `P` explícita dentro de la librería
`kfilter`: se almacena en una factorización U-D y se reconstruye cuando se llama
a `calculateP()`.

---

## 2. Estado, entrada, medición y tiempo

### 2.1 Estado

```text
x = [x, y, θ]ᵀ
```

- `x`, `y`: posición del robot en el marco `odom`.
- `θ`: orientación del robot respecto de `odom`.
- Estado inicial en el código: `x0 = (0, 0, 0)`.
- Covarianza inicial: `P0 = diag(0.1, 0.1, 0.1)`.

El estado se inicializa en el constructor de `LocalizerEKF`
(`localizer_ekf.cpp:8`). El origen del mapa se toma como la pose inicial del
robot.

### 2.2 Entrada `u`

```text
u = [v_x, v_y, ω]ᵀ
```

Es el twist medido por la odometría, expresado en el marco del robot:

- `v_x`: velocidad lineal en `x` del robot.
- `v_y`: velocidad lineal en `y` del robot. Es no nula porque el robot es
  mecanum y puede desplazarse lateralmente.
- `ω`: velocidad angular alrededor de `z`.

Sale de `/robot/odometry`, en `msg->twist.twist`:

- `u(1) = msg->twist.twist.linear.x`
- `u(2) = msg->twist.twist.linear.y`
- `u(3) = msg->twist.twist.angular.z`

Se recibe en `Localizer::on_odometry()` (`localizer.cpp:170`). No se usa
directamente la pose publicada por la odometría, sino sus velocidades.

### 2.3 Medición `z`

```text
z = [ρ, φ]ᵀ
```

- `ρ`: distancia estimada entre el robot y un landmark.
- `φ`: ángulo del landmark respecto de la orientación del robot.

Sale de `/landmarks`, que publica un `LandmarkArray`. Cada `Landmark` tiene los
campos:

```text
float32 range
float32 bearing
```

Ver `volume/robmovil_msgs/msg/Landmark.msg` y
`volume/robmovil_msgs/msg/LandmarkArray.msg`.

El detector LiDAR es el que produce `z`; el EKF no procesa el escaneo crudo.
El nodo `localizer` recibe `/landmarks` en
`Localizer::on_landmark_array()` (`localizer.cpp:92`).

### 2.4 Tiempo `Δt`

`Δt` es el tiempo transcurrido entre dos predicciones. Se usa para integrar
velocidades:

```text
desplazamiento = velocidad × Δt
```

Se obtiene de los timestamps de ROS 2 en
`Localizer::advance_time()` (`localizer.cpp:180`) y se guarda en el miembro
`delta_t` del filtro mediante `set_delta_t()` (`localizer_ekf.cpp:50`).

El nodo tiene un timer de predicción. Además, cuando llega un arreglo
de landmarks, se llama a `prediction()` con el timestamp del mensaje para
actualizar el tiempo hasta ese instante.

### 2.5 Resumen de fuentes

| Término | Qué es | De dónde sale | Dónde en el código |
|---|---|---|---|
| `x = [x, y, θ]` | Pose estimada en `odom` | Estado interno del filtro | `localizer_ekf.cpp:8` |
| `u = [v_x, v_y, ω]` | Velocidad del robot en su marco | `/robot/odometry` → `twist.twist` | `localizer.cpp:170` |
| `z = [ρ, φ]` | Distancia y ángulo a un landmark | `/landmarks` → `range`, `bearing` | `localizer.cpp:92` |
| `Δt` | Tiempo entre predicciones | Timestamps de ROS 2 | `localizer.cpp:180` |
| `P0` | Covarianza inicial de la pose | Configurada en el constructor | `localizer_ekf.cpp:8` |
| `w_t`, `Q` | Ruido de movimiento y su covarianza | Modelado/ajustado; no se mide | `localizer_ekf.cpp:165` |
| `v_t`, `R` | Ruido de medición y su covarianza | Modelado/ajustado; no se mide | `localizer_ekf.cpp:244` |

> **Nota de índices:** la librería `kfilter` se instancia con `BEG = 1`, por lo
> que en el código los vectores y matrices usan índices `1..n`. En este
> documento se usa notación matemática tradicional con índices desde 1 cuando
> corresponde, pero los ejemplos de código conservan `x(1)`, `x(2)`, etc.

---

## 3. Modelo de movimiento o modelo de proceso

### 3.1 Qué pregunta responde

El modelo de proceso responde:

> Si el robot estaba en `x_{t-1}` y durante `Δt` se movió con velocidades
> `(v_x, v_y, ω)`, ¿dónde debería estar ahora?

No usa landmarks. Es la integración cinemática de la odometría dentro del
filtro.

### 3.2 Ecuación implementada

```text
x_t = x_{t-1} + (v_x cos θ_{t-1} - v_y sin θ_{t-1}) Δt + w_x
y_t = y_{t-1} + (v_x sin θ_{t-1} + v_y cos θ_{t-1}) Δt + w_y
θ_t = θ_{t-1} + ω Δt + w_θ
```

Agrupado en forma matricial:

```text
x_t = [ x_{t-1} + (v_x cos θ_{t-1} - v_y sin θ_{t-1}) Δt ]   [ w_x ]
      [ y_{t-1} + (v_x sin θ_{t-1} + v_y cos θ_{t-1}) Δt ] + [ w_y ]
      [ θ_{t-1} + ω Δt                                  ]   [ w_θ ]
```

La orientación se normaliza en `(-π, π]` con `normalizaAngulo`.

### 3.3 Por qué aparecen `cos θ` y `sin θ`

Las velocidades `v_x` y `v_y` están expresadas en el marco del robot. Para
pasarlas al marco `odom` hay que rotarlas por la orientación del robot:

```text
[ v_x_odom ]   [ cos θ  -sin θ ] [ v_x ]
[ v_y_odom ] = [ sin θ   cos θ ] [ v_y ]
```

Luego se multiplica por `Δt` y se suma a la posición anterior. Esto es
exactamente la integración cinemática que también usa la odometría.

### 3.4 Ejemplo

Si el robot está en `(0, 0, 0)`, se mueve con `v_x = 0.5 m/s`, `v_y = 0` y
`Δt = 0.1 s`:

```text
x_t = 0 + 0.5 × 0.1 = 0.05
y_t = 0
θ_t = 0
```

Si el robot estuviera orientado a `θ = π/2` y se moviera con `v_x = 0.5 m/s`:

```text
x_t = 0 + (0.5 cos(π/2) - 0) × 0.1 = 0
y_t = 0 + (0.5 sin(π/2) + 0) × 0.1 = 0.05
```

El mismo movimiento en el marco del robot produce un desplazamiento en `y` en
el marco `odom` porque el robot está girado 90°.

### 3.5 Qué es `w_t`

`w_t` representa todo lo que el modelo de movimiento no captura exactamente:

- deslizamiento de las ruedas;
- errores de los codificadores;
- discretización del movimiento;
- diferencias entre el modelo cinemático y la dinámica real;
- pequeños errores de temporización.

No es una entrada de control ni una medición. Se modela como ruido gaussiano:

```text
w_t ~ N(0, Q)
```

En el código, `makeProcess()` (`localizer_ekf.cpp:261`) calcula solamente la
media:

```cpp
x(1) = x_old(1) + (vx * cos(theta) - vy * sin(theta)) * delta_t;
x(2) = x_old(2) + (vx * sin(theta) + vy * cos(theta)) * delta_t;
x(3) = angles::normalize_angle(theta + omega * delta_t);
```

No hay ningún `w_t` numérico sumado a `x`. El efecto de `w_t` se representa a
través de su covarianza `Q` cuando se propaga la incertidumbre.

### 3.6 Qué es `Q` y de dónde sale

`Q` es la covarianza de `w_t`:

```text
Q = E[w wᵀ]
```

En `makeBaseQ()` (`localizer_ekf.cpp:165`) está fijada como:

```text
Q = diag(0.001, 0.001, 0.0004)
```

Unidades:

- `Q(1,1)` y `Q(2,2)`: `m²`.
- `Q(3,3)`: `rad²`.

`Q` no se obtiene de una fórmula ni de una medición: es un parámetro de ajuste
del filtro. Cuanto mayor es `Q`, más incertidumbre se agrega en cada predicción
y más confianza se da a las mediciones. Cuanto menor es `Q`, más se confía en la
odometría.

Tomando los valores del código como varianzas, los desvíos equivalentes son
aproximadamente:

- `sqrt(0.001) ≈ 0.0316 m` para `x` e `y`;
- `sqrt(0.0004) = 0.02 rad ≈ 1.15°` para `θ`.

`Q` se suma en cada predicción; no está escalada por `Δt` en esta
implementación. Por eso, la incertidumbre efectiva por unidad de tiempo depende
de cada cuánto se ejecute `timeUpdateStep()`.

Los comentarios de `makeBaseQ()` y `makeBaseR()` no coinciden con algunos
valores numéricos asignados. Lo que usa realmente el filtro son los valores
asignados en el código, no el texto del comentario.

---

## 4. Matriz `A`: jacobiano del modelo de movimiento

### 4.1 Definición

`A` es la derivada del modelo de movimiento respecto del estado:

```text
A = ∂f / ∂x
```

No es una matriz de control, no es una rotación y no se elige a mano. Se deriva
de las ecuaciones de `f`.

### 4.2 Derivación

Para:

```text
f_x = x + (v_x cos θ - v_y sin θ) Δt
f_y = y + (v_x sin θ + v_y cos θ) Δt
f_θ = θ + ω Δt
```

las derivadas son:

```text
∂f_x/∂x = 1
∂f_x/∂y = 0
∂f_x/∂θ = -Δt (v_x sin θ + v_y cos θ)

∂f_y/∂x = 0
∂f_y/∂y = 1
∂f_y/∂θ = Δt (v_x cos θ - v_y sin θ)

∂f_θ/∂x = 0
∂f_θ/∂y = 0
∂f_θ/∂θ = 1
```

Por lo tanto:

```text
A = [ 1   0   -Δt (v_x sin θ + v_y cos θ) ]
    [ 0   1    Δt (v_x cos θ - v_y sin θ) ]
    [ 0   0             1               ]
```

### 4.3 Cómo se construye en el código

La librería `kfilter` separa la parte constante de la variable:

- `makeBaseA()` (`localizer_ekf.cpp:112`) inicializa `A` con la identidad.
- `makeA()` (`localizer_ekf.cpp:125`) actualiza las entradas variables de la
  tercera columna usando `x(3)` (la orientación), `u(1)`, `u(2)` y `delta_t`.

Por eso en `makeA()` no se vuelven a escribir todas las entradas: la matriz base
ya contiene los `1` y los `0` constantes, y la función modifica solamente
`A(1,3)` y `A(2,3)`.

`A` depende de la pose anterior, de la entrada actual y de `Δt`; se recalcula en
cada predicción. Si el robot estuviera quieto o si `Δt` fuera cero, las
entradas variables se anulan.

### 4.4 Para qué se usa `A`

`A` no se usa para calcular la media `x_t`; la media se calcula con `f`. `A` se
usa después para propagar la covarianza:

```text
P_t⁻ = A_t P_{t-1} A_tᵀ + W Q Wᵀ
```

Como el ruido es aditivo, `W = I₃`, y queda:

```text
P_t⁻ = A_t P_{t-1} A_tᵀ + Q
```

La idea es que un error en la pose anterior se transforma en un error en la
predicción. Por ejemplo, si la orientación es incierta, también lo será la
posición futura, porque no se sabe exactamente hacia dónde avanzó el robot.

En el código, `timeUpdateStep()` llama a `makeA()`, `makeQ()` y
`makeProcess()`, y luego ejecuta `timeUpdate()` (`ekfilter_impl.hpp:206`). La
librería implementa la propagación mediante factorización U-D; la ecuación
matricial anterior es la forma conceptual equivalente.

---

## 5. Modelo de medición o modelo de observación

### 5.1 Qué es y qué no es

El modelo de medición u observación es el **modelo directo del sensor**.
Responde:

> Si el robot está en la pose estimada `x = [x, y, θ]` y el landmark conocido
> está en `(x_j, y_j)`, ¿qué distancia y qué ángulo debería medir el LiDAR?

No es lo mismo que el detector ni que la asociación de datos:

| Pieza | Qué hace |
|---|---|
| Detector LiDAR | Genera la medición real `z = [ρ, φ]` a partir del escaneo |
| Asociación | Decide con qué landmark del mapa corresponde esa medición |
| Modelo de observación `h` | Calcula la medición **esperada** para un landmark y una pose estimada |

El detector ya produjo la medición real `z = [ρ, φ]`. El modelo de observación
no detecta landmarks: calcula la medición que debería verse y la compara con la
real para corregir la pose.

En el modelo probabilístico completo:

```text
z_t = h(x_t) + v_t
```

`x_t` representa la pose verdadera, que el filtro no conoce. En la práctica se
evalúa `h` usando la pose estimada `x⁻`:

```text
z_esperado = h(x⁻)
```

y se compara contra la medición real:

```text
dz = z_real - z_esperado
```

Ese `dz` es la **innovación**: la diferencia entre lo que el LiDAR midió y lo
que el modelo esperaba. El EKF usa esa diferencia para corregir la pose.

### 5.2 Elementos de la ecuación y landmark en el mapa

Los elementos del modelo son:

| Elemento | Qué es | Origen |
|---|---|---|
| `x = [x, y, θ]` | Pose del robot en `odom` | Media estimada por el filtro |
| `l_j = [x_j, y_j]` | Posición de un landmark en `odom` | Mapa `map_landmarks` |
| `h(x)` | Medición esperada `[ρ_esperado, φ_esperado]` | Modelo de observación |
| `z = [ρ, φ]` | Medición real | Detector LiDAR en `/landmarks` |
| `v_t` | Ruido de medición | No se mide; se modela con `R` |
| `R` | Covarianza de `v_t` | Parámetro fijo en `makeBaseR()` |
| `H` | Jacobiano `∂h/∂x` | Se calcula en `makeH()` |

Cada landmark del mapa se representa como un punto cartesiano en `odom`:

```text
l_j = [x_j, y_j]ᵀ
```

El mapa es un vector de landmarks (`map_landmarks`) en
`localizer_ekf.h`. Se inicializa con el primer arreglo de landmarks, asumiendo
que la pose del robot en ese momento es el origen `(0, 0, 0)` (`set_map()`,
`localizer_ekf.cpp:37`). En esta implementación los landmarks se tratan como
puntos fijos; su posición no forma parte del estado del EKF.

### 5.3 Ecuación de medición

```text
h(x) = [ ρ_esperado ]
       [ φ_esperado ]
```

Con:

```text
Δx = x_j - x
Δy = y_j - y
r  = sqrt(Δx² + Δy²)

ρ_esperado = r
φ_esperado = normalizaAngulo(atan2(Δy, Δx) - θ)
```

La primera componente es la distancia; la segunda es el ángulo relativo a la
orientación del robot.

Interpretación geométrica:

- `(Δx, Δy)` es el vector desde el robot hasta el landmark, expresado en `odom`.
- `r` es la longitud de ese vector: la distancia que debería medir el LiDAR.
- `atan2(Δy, Δx)` es la dirección del landmark en el marco `odom`.
- Restar `θ` expresa esa dirección en el marco del robot, que es como informa el
  LiDAR.
- `normalizaAngulo` mantiene el resultado en `(-π, π]`.

En el código, `makeMeasure()` (`localizer_ekf.cpp:291`) llama a
`landmark2measure()` (`localizer_ekf.cpp:369`), que realiza la misma
transformación usando la pose estimada actual. `landmark2measure()` construye
la transformación `world→robot`, transforma el landmark a ese marco relativo y
devuelve su longitud y su ángulo.

### 5.4 Ejemplos

Para el landmark en `(2, 0)`:

| Pose estimada del robot | Medición esperada `h(x)` |
|---|---|
| `(0, 0, 0)` | `ρ = 2`, `φ = 0` |
| `(0.5, 0, 0)` | `ρ = 1.5`, `φ = 0` |
| `(0, 0, π/2)` | `ρ = 2`, `φ = -π/2` |
| `(0.5, 0.5, 0)` | `ρ ≈ 1.581`, `φ ≈ -0.322 rad` |

Para el último caso:

```text
Δx = 2 - 0.5 = 1.5
Δy = 0 - 0.5 = -0.5
r  = sqrt(1.5² + 0.5²) ≈ 1.581
φ  = atan2(-0.5, 1.5) ≈ -0.322 rad ≈ -18.4°
```

Si la medición real del LiDAR fuera `z = (1.6, -0.3)`, la innovación sería:

```text
dz = z_real - z_esperado
   ≈ (1.6, -0.3) - (1.581, -0.322)
   ≈ (-0.019, 0.022)
```

Esa diferencia es la que usa el filtro para corregir la pose; no se corrige
directamente con el valor absoluto de la medición.

### 5.5 Jacobiano `H`

`H` es la derivada de `h` respecto de la pose:

```text
H = ∂h / ∂x
```

Definiendo `Δx = x_j - x`, `Δy = y_j - y` y `r = sqrt(Δx² + Δy²)`:

```text
H = [ -Δx/r      -Δy/r       0 ]
    [  Δy/r²     -Δx/r²     -1 ]
```

`H` tiene dimensiones `2 × 3`: dos filas porque la medición tiene dos
componentes (`ρ`, `φ`) y tres columnas porque la pose tiene tres (`x`, `y`,
`θ`).

- La primera fila indica cómo cambia la distancia esperada si cambia la pose.
- La segunda fila indica cómo cambia el ángulo esperado.
- La derivada de `ρ` respecto de `θ` es cero porque la distancia depende de la
  posición, no de la orientación del robot.
- La última columna de la segunda fila es `-1` porque, si el robot gira `+δ`,
  el ángulo relativo al landmark disminuye en `δ`.

Para el landmark en `(2, 0)` con el robot en `(0, 0, 0)`:

```text
Δx = 2, Δy = 0, r = 2

H = [ -1     0      0 ]
    [  0    -0.5   -1 ]
```

`H` no se usa para calcular la medición esperada; se usa después, junto con
`R` y la covarianza de la pose, para calcular la corrección:

```text
S = H P⁻ Hᵀ + V R Vᵀ
K = P⁻ Hᵀ S⁻¹
x⁺ = x⁻ + K (z_real - h(x⁻))
P⁺ = (I - K H) P⁻
```

`H` se calcula en `makeH()` (`localizer_ekf.cpp:191`) para cada landmark
asociado. La función usa `correspondence_landmark`, que es el landmark del mapa
elegido por la asociación.

### 5.6 Ruido de medición `R`

`R` es la covarianza del ruido de medición `v_t`:

```text
v_t ~ N(0, R)
```

En `makeBaseR()` (`localizer_ekf.cpp:244`) está fijada como:

```text
R = [ 0.001       0          ]
    [ 0           7.615435×10⁻⁵ ]
```

Unidades:

- `R(1,1)`: varianza de la distancia, en `m²`.
- `R(2,2)`: varianza del ángulo, en `rad²`.

Tomando los valores como varianzas:

- distancia: `sqrt(0.001) ≈ 0.0316 m` (aproximadamente 3.16 cm);
- ángulo: `sqrt(7.615435×10⁻⁵) ≈ 0.008727 rad ≈ 0.5°`.

Como el ruido es aditivo, `V = I₂` (`makeBaseV()`,
`localizer_ekf.cpp:228`), por lo que `V R Vᵀ = R`.

`R` no sale del detector: el `LandmarkArray` solo informa `range` y `bearing`,
sin covarianza por landmark. Es un parámetro fijo del modelo de sensor en esta
implementación. Cuanto mayor es `R`, menos se corrige la pose con esa medición;
cuanto menor es `R`, más se confía en ella.

### 5.7 Asociación de datos

Antes de corregir, hay que decidir a qué landmark del mapa corresponde la
medición:

1. Se convierte la medición `(ρ, φ)` a coordenadas cartesianas del mapa usando
   la pose estimada actual (`measure2landmark()`, `localizer_ekf.cpp:333`).
2. Se busca el landmark del mapa más cercano dentro de un radio de
   `NEAREST_NEIGHBOR_RADIUS = 1.5 m`
   (`find_corresponding_landmark()`, `localizer_ekf.cpp:303`).
3. Si se encuentra, se actualiza el filtro con ese landmark.
4. Si no se encuentra, se agrega como landmark nuevo.
5. La función de alta incluye una comprobación con
   `NEW_LANDMARK_MIN_DISTANCE = 0.5 m`, pero en este flujo es redundante: al no
   haber correspondencia dentro de 1.5 m, ningún landmark puede estar a menos
   de 0.5 m.

La asociación no calcula una covarianza de landmark; simplemente elige el punto
del mapa que se usará como `correspondence_landmark`.

### 5.8 Flujo completo de la corrección

1. El detector publica una medición real `z = [ρ, φ]` en `/landmarks`.
2. `Localizer::on_landmark_array()` (`localizer.cpp:92`) recorre los landmarks
   del mensaje.
3. Para cada uno, `ekf.set_measure(z)` (`localizer_ekf.cpp:59`) convierte la
   medición a coordenadas cartesianas del mapa usando la pose estimada actual y
   busca el landmark del mapa más cercano.
4. Si hay correspondencia, se ejecuta `ekf.measureUpdateStep(z)`
   (`localizer.cpp:145`).
5. Dentro de `measureUpdateStep()` (`ekfilter_impl.hpp:266`) se calculan `H`,
   `R`, `V` y la medición esperada `h(x⁻)`.
6. Se calcula la innovación `dz = z_real - h(x⁻)` y se actualiza la pose y la
   covarianza con `R` y `H`.
7. La actualización final se realiza en `measureUpdate()` (`ekfilter_impl.hpp:743`).
   Para `z = [ρ, φ]`, la librería procesa las componentes de manera secuencial;
   conceptualmente es la actualización conjunta con `R`.

Si no se encuentra correspondencia, no se ejecuta la corrección: la medición se
usa para agregar un landmark nuevo si está suficientemente lejos de los
existentes, o se descarta si está demasiado cerca.

---

## 6. Matrices y parámetros: qué se calcula y qué se configura

| Símbolo | Significado | ¿Se calcula o se configura? | Dónde y cuándo |
|---|---|---|---|
| `x` | Media de la pose `[x, y, θ]` | Se estima | `makeProcess()` y `measureUpdateStep()` |
| `P` | Covarianza de la pose | Se propaga y corrige | Internamente en `kfilter`; se consulta con `calculateP()` |
| `f` | Modelo de movimiento | Se implementa | `makeProcess()`, `localizer_ekf.cpp:261` |
| `A` | Jacobiano `∂f/∂x` | Se deriva y calcula | `makeBaseA()` + `makeA()`, cada predicción |
| `w` | Ruido de proceso | Se modela | No se muestrea en el código; se representa con `Q` |
| `W` | Jacobiano `∂f/∂w` | Se configura | `makeBaseW()`, es `I₃` |
| `Q` | Covarianza de `w` | Se configura | `makeBaseQ()`, fija |
| `h` | Modelo de medición | Se implementa | `makeMeasure()`, `localizer_ekf.cpp:291` |
| `H` | Jacobiano `∂h/∂x` | Se deriva y calcula | `makeH()`, por cada landmark asociado |
| `v` | Ruido de medición | Se modela | No se muestrea; se representa con `R` |
| `V` | Jacobiano `∂h/∂v` | Se configura | `makeBaseV()`, es `I₂` |
| `R` | Covarianza de `v` | Se configura | `makeBaseR()`, fija |
| `P0` | Covarianza inicial de la pose | Se configura | Constructor `LocalizerEKF`, `localizer_ekf.cpp:8` |
| `Δt` | Tiempo entre predicciones | Se mide | `advance_time()` y `set_delta_t()` |

### 6.1 Respuesta corta: ¿vienen dadas?

- **`A` no viene dada:** se obtiene derivando el modelo de movimiento. En el
  código se arma con una parte base (`makeBaseA()`) y una parte variable que se
  recalcula en cada predicción (`makeA()`).
- **`H` no viene dada:** se obtiene derivando el modelo de medición y se calcula
  para cada landmark asociado (`makeH()`).
- **`Q` no viene dada por el sensor:** se elige como parámetro de ajuste del
  filtro y se fija en `makeBaseQ()`.
- **`R` no viene dada por el detector:** se elige como parámetro de ajuste del
  sensor y se fija en `makeBaseR()`.
- **`W` y `V`** son identidad porque el ruido es aditivo.
- **`P0`** se elige como incertidumbre inicial de la pose.

La librería `kfilter` no inventa estos valores: llama a los métodos virtuales de
`LocalizerEKF` para que la clase derivada llene las matrices. Los métodos
`makeBase*()` se ejecutan cuando se dimensiona o inicializa el filtro; los
métodos `make*()` se ejecutan en cada predicción o actualización.

---

## 7. Dónde se agrega y se reduce la incertidumbre

No hay una variable separada llamada “certeza”. La certeza está representada
por la covarianza `P`: una `P` más grande significa más incertidumbre; una `P`
más chica significa más certeza.

### 7.1 Predicción: se agrega incertidumbre

En cada predicción:

```text
x⁻ = f(x, u)
P⁻ = A P Aᵀ + W Q Wᵀ
```

El término `Q` representa la incertidumbre nueva que introduce el movimiento.
Aunque el modelo de movimiento fuera perfecto en su forma, `Q` reconoce que la
odometría y el modelo no son exactos. Por eso, si no llega ninguna medición,
`P` crece.

En el código:

- `Localizer::prediction()` (`localizer.cpp:70`) llama a `advance_time()` y
  luego a `ekf.timeUpdateStep(u)`.
- `timeUpdateStep()` (`ekfilter_impl.hpp:206`) calcula `A`, `W`, `Q` y la nueva
  media con `makeProcess()`, y actualiza la covarianza en `timeUpdate()`
  (`ekfilter_impl.hpp:671`).

### 7.2 Corrección: se reduce incertidumbre con la medición

Cuando hay una medición asociada:

```text
z_esperado = h(x⁻)
S = H P⁻ Hᵀ + V R Vᵀ
K = P⁻ Hᵀ S⁻¹
x⁺ = x⁻ + K (z_medido - z_esperado)
P⁺ = (I - K H) P⁻
```

`R` es la incertidumbre de la medición y `H` indica cómo se relaciona la
medición con la pose. La ganancia `K` decide cuánto corregir:

- Si `R` es grande, la medición es poco confiable y `K` corrige poco.
- Si `R` es chica, la medición es confiable y `K` corrige más.
- Si `Q` es grande, la predicción es menos confiable y la medición tiene más
  peso relativo.

En el código:

- `Localizer::on_landmark_array()` (`localizer.cpp:92`) recorre los landmarks.
- Para cada uno llama a `ekf.set_measure(z)` (`localizer_ekf.cpp:59`), que
  convierte la medición a coordenadas del mapa y busca la correspondencia.
- Si hay correspondencia, llama a `ekf.measureUpdateStep(z)` (`localizer.cpp:145`).
- Dentro de `measureUpdateStep()` (`ekfilter_impl.hpp:266`) se calculan `H`,
  `V`, `R`, `z_esperado` y el vector de innovación:

```text
dz = z_medido - z_esperado
```

- Luego `measureUpdate()` (`ekfilter_impl.hpp:743`) actualiza la media y la
  covarianza.
- Para una medición `z = [ρ, φ]`, la librería procesa las componentes de manera
  secuencial; conceptualmente es la actualización con `R` descrita arriba.

### 7.3 Los landmarks en esta implementación

El estado del EKF contiene solamente la pose del robot:

```text
x = [x, y, θ]
```

Las posiciones de los landmarks **no** forman parte del estado y no tienen una
covarianza propia en esta implementación. El mapa es un conjunto de puntos
fijos que se inicializa con la primera observación y luego se usa como
referencia. Por eso no hay un `P_landmark` ni una matriz de covarianza por
landmark.

La incertidumbre de la medición de un landmark entra únicamente por `R`: el
detector no publica covarianzas por landmark, sino solo `range` y `bearing`.
Cuando se actualiza con un landmark asociado, el filtro reduce la incertidumbre
de la pose del robot, no la del landmark.

### 7.4 Flujo de ejecución resumido

1. **Timer de predicción:**
   - avanza el tiempo;
   - ejecuta `timeUpdateStep(u)` con la última velocidad de odometría;
   - publica la pose estimada.
2. **Llegada de `/landmarks`:**
   - si `only_prediction` está activo o hay menos de `min_landmark_size`
     landmarks, no se hace nada;
   - si es la primera lectura válida, se inicializa el mapa asumiendo pose
     `(0, 0, 0)` y no se corrige el estado;
   - si ya existe el mapa, se predice hasta el timestamp del escaneo;
   - para cada landmark: se asocia y, si hay correspondencia, se ejecuta
     `measureUpdateStep(z)`; si no, se agrega al mapa si está suficientemente
     lejos de los existentes;
   - se publica la nueva pose.
3. **Sin landmarks:**
   - solo actúa la predicción; la covarianza aumenta por `Q`.

---

## 8. Limitaciones y observaciones de implementación

- **`Q` y `R` son constantes fijadas en el código.** No se calibraron a partir
  de datos experimentales en esta implementación.
- **`Q` no se escala con `Δt`.** Se suma en cada predicción, aunque el intervalo
  entre predicciones pueda variar.
- **No hay covarianza de landmarks.** El mapa es determinista; el filtro estima
  solo la pose del robot. Esto lo convierte en un esquema de localización con
  mapa conocido/inicializado, no en un SLAM completo.
- **El mapa se inicializa en el origen.** La primera observación se almacena
  asumiendo que el robot está en `(0, 0, 0)`. Un error en esa suposición afecta
  la referencia del mapa.
- **La asociación es por vecino más cercano.** Usa un radio de `1.5 m` y una
  distancia mínima de `0.5 m` para agregar landmarks nuevos. Una asociación
  incorrecta puede corregir la pose con el landmark equivocado.
- **`H` tiene un caso especial para landmarks muy cercanos.** En `makeH()` se
  usa una `H` “fake” si la distancia al landmark es demasiado pequeña, para
  evitar problemas numéricos.
- **La librería usa factorización U-D.** Internamente no se almacena `P`
  directamente, sino una factorización para mejorar la estabilidad numérica. La
  ecuación `P⁻ = A P Aᵀ + W Q Wᵀ` describe la operación conceptual.
- **Los comentarios de `Q` y `R` no coinciden con los valores efectivos.** Lo que
  usa el filtro son los valores asignados en `makeBaseQ()` y `makeBaseR()`.
- **Índices 1-based.** La librería se instancia con `BEG = 1`; por eso en el
  código se usan `x(1)`, `x(2)`, `x(3)` para las tres componentes del estado.

---

## 9. Mapa rápido de archivos y líneas

| Archivo | Contenido relevante |
|---|---|
| `volume/robmovil_ekf/src/localizer_ekf.cpp:8` | Constructor, estado inicial `x0` y covarianza `P0` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:37` | `set_map()`: inicialización del mapa |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:59` | `set_measure()`: conversión y búsqueda de correspondencia |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:112` | `makeBaseA()`: parte constante de `A` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:125` | `makeA()`: jacobiano `A` dependiente de la pose y la entrada |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:147` | `makeBaseW()`: `W = I₃` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:165` | `makeBaseQ()`: covarianza de proceso `Q` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:179` | `makeBaseH()`: inicialización de `H` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:191` | `makeH()`: jacobiano de medición |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:228` | `makeBaseV()`: `V = I₂` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:244` | `makeBaseR()`: covarianza de medición `R` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:261` | `makeProcess()`: modelo de movimiento `f` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:291` | `makeMeasure()`: modelo de medición `h` |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:303` | `find_corresponding_landmark()`: asociación por vecino más cercano |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:333` | `measure2landmark()`: polar del robot a cartesiano del mapa |
| `volume/robmovil_ekf/src/localizer_ekf.cpp:369` | `landmark2measure()`: cartesiano del mapa a polar esperado |
| `volume/robmovil_ekf/src/localizer.cpp:70` | `prediction()`: avance de tiempo y `timeUpdateStep()` |
| `volume/robmovil_ekf/src/localizer.cpp:92` | `on_landmark_array()`: inicialización/actualización con landmarks |
| `volume/robmovil_ekf/src/localizer.cpp:170` | `on_odometry()`: lectura de `u` desde `/robot/odometry` |
| `volume/robmovil_ekf/src/localizer.cpp:180` | `advance_time()`: cálculo de `Δt` |
| `volume/kfilter/src/kalman/kalman/ekfilter_impl.hpp:206` | `timeUpdateStep()`: predicción EKF |
| `volume/kfilter/src/kalman/kalman/ekfilter_impl.hpp:266` | `measureUpdateStep()`: corrección EKF |
| `volume/kfilter/src/kalman/kalman/ekfilter_impl.hpp:671` | `timeUpdate()`: propagación U-D de la covarianza |
| `volume/kfilter/src/kalman/kalman/ekfilter_impl.hpp:743` | `measureUpdate()`: actualización U-D con una medición |
| `volume/robmovil_msgs/msg/Landmark.msg` | Campos `range` y `bearing` de cada landmark |
| `volume/robmovil_msgs/msg/LandmarkArray.msg` | Arreglo de landmarks con encabezado ROS |
