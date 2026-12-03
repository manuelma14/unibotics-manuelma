# Construcción de un mapa de ocupación probabilístico con láser
## Realizado por Manuel Martínez Arranz (m.martineza.2024@alumnos.urjc.es)
## Enunciado
Programa un robot equipado con sensor laser y con autolocalización (HAL.getOdom) para que se construya un mapa de ocupación probabilístico, en forma de rejilla, de la nave industrial en la que se encuentra.
- Para ello hay que (a) programar un algoritmo de exploración (visitando zonas no exploradas) que haga navegar al robot deambulando por el entorno para cubrir su totalidad y (b) programar el algoritmo de construcción del gridmap probabilístico.
- La construcción del mapa incluirá el modelo probabilístico sensorial y la combinación de evidencias siguiendo la regla de Bayes. El sensor láser apenas se abre angularmente, de modo que la geometría axial es buena aproximación.
- Incorpora también mecanismos de saturación vistos en clase para que la inercia probabilística no sea excesiva.
- Una prueba interesante en este ejercicio es que utilices tu técnica de construcción del mapa sobre HAL.getOdom2 y HAL.getOdom3, que tienen mayor ruido, y observes cómo se deteriora el mapa generado. Esta prueba ilustra muy bien la sensibilidad que tiene la calidad del mapa con la precisión de la localización disponible.

[![[Unibotics] RoboticsAcademy - Laser Mapping - YouTube](https://res.cloudinary.com/marcomontalbano/image/upload/v1796295445/video_to_markdown/images/youtube--8pDsqMVAsv0-c05b58ac6eb4c4700831b2b3070cd403.jpg)](https://www.youtube.com/watch?v=8pDsqMVAsv0&t=1s "[Unibotics] RoboticsAcademy - Laser Mapping - YouTube")

## API
- Básicos: `import WebGUI, import HAL, import Frequency`.
- Concretos: `HAL.getOdom(), HAL.getLaserData(), HAL.setV(), HAL.setW(), WebGUI.poseToMap(), WebGUI.setUserMap()`.
- Matemáticas: `import math, import random, import numpy as np`.

## Desarrollo
El programa tiene dos partes que funcionan a la vez dentro del mismo bucle (a 50 Hz): una **máquina de estados** que mueve al robot por la nave (exploración) y la **construcción del mapa**, que en cada barrido del láser suma evidencias de libre u ocupado a las celdas de una rejilla de 1500 x 970 píxeles. El programa sigue estos pasos:

### 1. Lectura del láser
`HAL.getLaserData()` devuelve **360 lecturas**, una por grado, con un alcance máximo (`maxRange`) de **3.5 m**. La función `get_laser()` convierte cada lectura en una tupla `(distancia, ángulo, impacto)` en el sistema de referencia del robot:
- El ángulo de cada rayo se calcula a partir de los datos del propio láser: `minAngle + i * paso`, con `paso = (maxAngle - minAngle) / 360`.
- Las lecturas no válidas (`nan` o `-inf`) se descartan.
- Si la lectura es `inf` o llega al alcance máximo, el rayo **no tiene eco** (no ha rebotado en nada): solo aporta información de espacio libre, y se marca libre hasta `NO_ECHO_RANGE = 3.5` m.
- Si la lectura es menor, el rayo **tiene eco**: hay un obstáculo a esa distancia.

> [!WARNING]
> El láser no empieza a medir donde dice. Aunque indica que su primer rayo está a 90°, en realidad el **primer rayo apunta hacia delante**. Lo comprobamos poniendo el robot frente a una pared. Por eso al ángulo se le restan 90° (`π/2`):
> ```python
> angle = laser.minAngle + i * step - math.pi / 2
> ```
> Sin este ajuste, el mapa sale girado 90° y las paredes aparecen en sitios donde no están.

### 2. Modelo sensorial (geometría axial)
El modelo sensorial dice **cómo se interpreta una lectura**. Las diapositivas de teoría presentan el modelo del sonar con geometría axial, cónica o lobular. Como el láser apenas se abre angularmente, se usa la **geometría axial**: cada rayo es una línea recta desde el robot hasta el punto de impacto.
- Las celdas que **atraviesa** el rayo probablemente están libres: `p(ocupada | obs) = 0.3`.
- La celda donde **rebota** el rayo probablemente está ocupada: `p(ocupada | obs) = 0.9`.
- Lo que hay **detrás** del impacto no se toca, porque el láser no lo ve.

Para pintar el rayo, `build_map()` pasa la posición del robot y el punto final del rayo (calculado con la pose de la odometría y el ángulo del rayo en el mundo, `yaw + ángulo`) de coordenadas del **mundo** a **píxeles** del mapa con `WebGUI.poseToMap()`, y recorre los píxeles intermedios uno a uno.

> [!NOTE]
> Nunca se usa `p(ocupada | obs) = 0` ni `1`. Las diapositivas avisan de que con esos valores la celda **se satura** y ninguna evidencia posterior podría cambiarla.

### 3. Combinación de evidencias con la regla de Bayes
Siguiendo las diapositivas, cada celda guarda su creencia como **ratio de probabilidad** `ρ = p / (1 - p)`, y la regla de Bayes la actualiza con cada observación:

`ρ_mapa(C, t) = ρ_obs / ρ_apriori * ρ_mapa(C, t - 1)`

Al principio todas las celdas son desconocidas (`p = 0.5`), así que `ρ_apriori = 1`. Para no multiplicar, en el código se guarda el **logaritmo del ratio** (log-odds) en `log_map`, y la multiplicación se convierte en una **suma**:
- `L_FREE = log(0.3 / 0.7) ≈ -0.85` en las celdas libres (baja la creencia).
- `L_OCC = log(0.9 / 0.1) ≈ +2.20` en la celda del impacto (sube la creencia).

Un valor de 0 equivale a `p = 0.5` (desconocido), los positivos a ocupado y los negativos a libre. Para mostrar el mapa se vuelve a probabilidad con `p = 1 / (1 + e^-l)` y se pinta el píxel en escala de grises (blanco libre, negro ocupado, gris desconocido) con `WebGUI.setUserMap()`.

> [!NOTE]
> Una lectura de ocupado pesa unas **2.6 veces** más que una de libre (`2.20 / 0.85`). Es la misma idea que el enfoque histográmico de las diapositivas (`+3` ocupado, `-1` libre): se tarda menos en incorporar un obstáculo que un hueco. Así una pared vista una sola vez no la borran enseguida los rayos que pasan rozando a su lado.

> [!IMPORTANT]
> En una primera versión cada rayo marcaba sus celdas libres y su celda ocupada antes de pasar al siguiente, y el rayo vecino **borraba la pared** que acababa de marcar el anterior: las paredes casi no se veían negras. La solución fue guardar los impactos en una lista y actualizar las celdas **ocupadas al final**, después de todas las libres.

### 4. Saturación
Las diapositivas explican el problema de la **inercia** del enfoque probabilístico: la inercia depende de la certeza acumulada, y si una celda ha recibido 100 lecturas de libre hacen falta otras 100 de ocupado para cambiarla. Para limitarla, la creencia de cada celda se **recorta** entre dos valores:

```python
l = min(max(log_map[y, x] + value, L_MIN), L_MAX)
```

con `L_MAX = log_odds(0.95)` y `L_MIN = -L_MAX` (equivale a `p ∈ [0.05, 0.95]`).

> [!NOTE]
> Con estos valores, una celda totalmente libre pasa a ocupada con **2 lecturas** de ocupado, y una celda totalmente ocupada pasa a libre con **4 lecturas** de libre, por mucho tiempo que lleve en ese estado.

### 5. Independencia de las medidas
La documentación del ejercicio indica que las medidas deben ser **independientes**: dos barridos tomados casi en el mismo sitio están muy correlacionados y harían que el mapa se confiara demasiado. Por eso el mapa **solo se actualiza** cuando el robot avanza y se ha movido más de **0.3 m** o ha girado más de **0.2 rad** desde la última actualización.

> [!IMPORTANT]
> El mapa tampoco se actualiza mientras el robot **retrocede o gira**. Al girar a 1.5 rad/s, entre que se lee la pose y llega el barrido el robot ya ha girado unos grados, y cada rayo se pintaba un poco girado: aparecían **picos en forma de abanico** en los bordes de la zona libre. Girando en el sitio tampoco se pierde información, porque el láser ya ve los 360°.

### 6. Exploración
La documentación propone cuatro tipos de exploración: aleatoria, siguiendo paredes, sistemática (cortacésped) y por fronteras. Se eligió la **exploración aleatoria** de la práctica 1, para construir la solución paso a paso. Es una máquina de estados con tres estados:
- **FORWARD:** avanza a `1.4` m/s. Si detecta un obstáculo, pasa a retroceder.
- **BACKWARD:** retrocede a `-0.4` m/s durante un número aleatorio de iteraciones (80–160).
- **TURNING:** gira en el sitio a `±1.5` rad/s, con sentido aleatorio, durante 50–300 iteraciones, y vuelve a avanzar.
![](https://github.com/manuelma14/unibotics-manuelma/blob/main/laser-mapping/img/M%C3%A1quina%20de%20estados%20para%20navegaci%C3%B3n%20inteligente.png)
`BACKWARD` y `TURNING` comparten el mismo contador, porque los dos son estados temporizados que solo esperan a que se cumpla su duración.

Para detectar obstáculos, `obstacle_ahead()` no mira un rango fijo de índices, sino un **pasillo** delante del robot: pasa cada impacto a coordenadas del robot (`adelante = d * cos(ángulo)`, `lateral = d * sin(ángulo)`) y comprueba si está a menos de **1 m** por delante y a menos de **0.5 m** (medio ancho del robot) hacia los lados.

> [!TIP]
> En el bucle, la comprobación de obstáculos se hace **antes** que la construcción del mapa. Recorrer los 360 rayos píxel a píxel es lento, y si se hiciera primero, el robot avanzaría a 1.4 m/s durante ese tiempo sin mirar delante y acabaría comiéndose las paredes. Por la misma razón, `update_cell()` actualiza **solo el píxel** de la celda que cambia en la imagen que se muestra (`user_map`), en lugar de recalcular la imagen entera de 1500 x 970 en cada barrido.

### 7. Odometría con ruido
El robot se localiza con `HAL.getOdom()`, que acumula error con el tiempo. Los rayos se colocan en el mapa a partir de esa pose, así que cualquier error de la odometría se traslada directamente al mapa.

## Resultado
Se han realizado un total de cinco ejecuciones: tres en el entorno _small warehouse_ (con niveles de ruido low, medium y high) y dos en _warehouse_ (ambas con nivel low). Cada prueba tiene una **duración de dos minutos** aproximadamente. Este tiempo resulta suficiente para evaluar la **eficiencia en la construcción del mapa**. Cabe destacar que el efecto del ruido se aprecia principalmente en el panel izquierdo, donde se contrasta la posición real con la estimada por odometría (odom).

### Vídeo de la solución:
[![P5: Robot que se construye un mapa (de rejilla y probabilístico) en un almacen industrial - YouTube](https://res.cloudinary.com/marcomontalbano/image/upload/v1796296382/video_to_markdown/images/youtube--ZFi4uG-fYOo-c05b58ac6eb4c4700831b2b3070cd403.jpg)](https://www.youtube.com/watch?v=ZFi4uG-fYOo "P5: Robot que se construye un mapa (de rejilla y probabilístico) en un almacen industrial - YouTube")

A continuación, podemos ver una tabla comparativa entre las distintas ejecuciones:
### Prueba con odometría ruidosa:
| Low Noise | Medium Noise | High Noise |
|:---:|:---:|:---:|
| ![](https://github.com/manuelma14/unibotics-manuelma/blob/main/laser-mapping/img/low.png) | ![](https://github.com/manuelma14/unibotics-manuelma/blob/main/laser-mapping/img/med.png) | ![](https://github.com/manuelma14/unibotics-manuelma/blob/main/laser-mapping/img/high.png) |
### Ejecución warehouse low noise:
| Ejecución #1 | Ejecución #2 |
|:---:|:---:|
| ![](https://github.com/manuelma14/unibotics-manuelma/blob/main/laser-mapping/img/ej1.png) | ![](https://github.com/manuelma14/unibotics-manuelma/blob/main/laser-mapping/img/ej2.png) |

## Conclusión
La solución construye un mapa de ocupación probabilístico de la nave usando el modelo sensorial **axial** del láser y la **regla de Bayes** en forma de log-odds, que convierte la combinación de evidencias en una simple suma. La **saturación** entre 0.05 y 0.95 evita que las celdas acumulen una certeza excesiva, de modo que unas pocas lecturas bastan para corregirlas.


El ajuste de parámetros (probabilidades del modelo sensorial, límites de saturación, distancia y ancho del pasillo de obstáculos, velocidades y duraciones aleatorias de los estados) se hizo de forma **empírica**.


Como limitación, la exploración es aleatoria: el robot no busca a propósito las zonas que aún no ha visitado, sino que las cubre por azar. Por eso tarda en llegar a los rincones y puede dejar zonas sin explorar. Aun así, los resultados obtenidos en ejecuciones de apenas 2 o 3 minutos son **bastante sólidos y representativos**, y con un mayor tiempo de ejecución se lograría cubrir la totalidad del mapa. Además, la calidad del mapa depende por completo de la odometría: con ruido alto el mapa se deteriora.
