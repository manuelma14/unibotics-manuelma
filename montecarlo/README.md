# Autolocalización Monte Carlo adaptativa (AMCL) con láser
## Realizado por Manuel Martínez Arranz (m.martineza.2024@alumnos.urjc.es)
## Enunciado
Programa un robot equipado con un láser y odometría para que se autolocalice de modo fiable en un entorno doméstico cuyo mapa se conoce. Implementa el algoritmo de autolocalización probabilística **Monte Carlo adaptativo (AMCL)**, basado en una población dinámica de partículas, cada una de ellas con una posición, orientación y peso.
- Programa el **modelo probabilístico de observación láser**, que compara la observación recogida por el sensor con la observación teórica desde la posición de cada partícula.
- Materializa el **modelo probabilístico de movimiento** con el movimiento incremental medido con la odometría.
- Para generar las poblaciones sucesivas programa el **algoritmo de la ruleta** y, cuando la población degenere, reiníciala en posiciones aleatorias.
- Haz **dinámico el número de partículas** de la población, adaptativo, de modo que cuando está bien localizado se reduce para reducir el coste computacional y cuando está perdido lo aumenta.
- En cada iteración, el algoritmo tiene que entregar (y visualizar claramente) la **posición-orientación estimada** del robot.

[![[Unibotics] RoboticsAcademy - Monte Carlo Laser Localization - YouTube](https://res.cloudinary.com/marcomontalbano/image/upload/v1797505882/video_to_markdown/images/youtube--A65yY5il09U-c05b58ac6eb4c4700831b2b3070cd403.jpg)](https://www.youtube.com/watch?v=A65yY5il09U&t=3s "[Unibotics] RoboticsAcademy - Monte Carlo Laser Localization - YouTube")

## API
- Básicos: `import WebGUI, import HAL, import Frequency`.
- Concretos: `HAL.getOdom(), HAL.getLaserData(), HAL.setV(), HAL.setW(), WebGUI.getMap(), WebGUI.poseToMap(), WebGUI.mapToPose(), WebGUI.showParticles(), WebGUI.showPosition()`.
- Matemáticas: `import math, import numpy as np`.

## Desarrollo
El programa es un **filtro de partículas** que sigue los ingredientes de las diapositivas de localización probabilística muestreada: una **población de partículas** que representa la función de densidad de probabilidad de la pose, un **modelo de movimiento** que desplaza las partículas, un **modelo de observación** que actualiza sus pesos y el **algoritmo de la ruleta** para crear la población siguiente. Sobre esto se añade lo que hace al filtro **adaptativo** (AMCL): el tamaño de la población cambia según lo localizado que esté el robot. Todo funciona dentro del mismo bucle (a 10 Hz), junto con un movimiento sencillo del robot. El programa sigue estos pasos:

<img width="1728" height="2304" alt="Gemini_Generated_Image_15db8867fd3adc84" src="https://github.com/user-attachments/assets/881cf4a1-bb0c-445d-ac5d-b91dc8e1bb60" />


### 1. Mapa y coordenadas
`WebGUI.getMap()` devuelve la imagen de la casa (1012 x 1012 píxeles, RGBA). Para saber si un punto del mundo es suelo libre, `is_free()` lo pasa a píxel con `WebGUI.poseToMap()` y mira el canal rojo de ese píxel: blanco = libre, negro = pared. Los puntos que caen fuera del mapa se consideran pared.

> [!WARNING]
> En la primera versión las partículas **nunca convergían**. Había dos errores al leer el mapa:
> - Los valores del mapa van de **0 a 1**, no de 0 a 255 como en anteriores prácticas.
> - `WebGUI.poseToMap()` devuelve **`[fila, columna]`** de la imagen, no `[columna, fila]` (y `mapToPose()` recibe los mismos `(fila, columna)`).

### 2. Población de partículas
Cada partícula es una lista `[wx, wy, wyaw, w]`: una **hipótesis** de la pose `(x, y, θ)` del robot en coordenadas del mundo y un **peso** `w` que estima su probabilidad. Como dicen las diapositivas, frente a la localización discretizada en rejilla, la población **concentra el cálculo en las zonas plausibles** y usa muchas menos muestras que celdillas.

### 3. Población inicial: localización global
`create_random_particles()` reparte `N_MAX = 1750` partículas al azar por el mapa, con orientación aleatoria y el mismo peso `1/n`. Se elige un píxel al azar, se pasa al mundo con `WebGUI.mapToPose()` y solo se acepta si `is_free()` dice que es suelo libre. Así no se gasta cálculo en partículas que nacen dentro de muros o fuera de la casa (aunque no pasaría si nada si se diese este caso, ya que se descartarían en nuevas interacciones).

### 4. Actualización solo cuando el robot se mueve
El filtro solo ejecuta el ciclo de predicción, corrección y remuestreo cuando la odometría indica que el robot ha **avanzado al menos 10 cm o girado al menos 0.1 rad** desde la última actualización.

La referencia `prev_odom` solo se actualiza cuando se aplica el movimiento. Si se actualizara en cada iteración, los movimientos pequeños (menores de 10 cm) se perderían.

### 5. Modelo probabilístico de movimiento
Las diapositivas explican que, tras cada acción, *"la probabilidad se desplaza (y se dispersa un poquito)"*, porque la odometría acumula errores por deslizamiento, holguras o irregularidades del suelo. `move_particles()` calcula a partir de `HAL.getOdom()` el incremento recorrido `Δd` y el giro `Δθ`, y se lo aplica a cada partícula **según su propia orientación**: primero gira `Δθ` y luego avanza `Δd` hacia donde mira. A los dos incrementos se les suma un **ruido gaussiano** (`σ = 0.02` m y `σ = 0.02` rad, distinto para cada partícula), que modela la incertidumbre del movimiento y abre un poco la nube.

> [!NOTE]
> El robot solo avanza o gira en el sitio (nunca va marcha atrás), así que basta con la distancia `Δd = √(Δx² + Δy²)` sin signo.

### 6. Modelo probabilístico de observación láser
Usamos el Pioneer con láser: la probabilidad de una pose depende de lo que se parezcan el **láser real** y el **láser teórico** que se vería desde esa pose según el mapa:

`p(XYθ | obs) = e^(-distancia(obs_real - obs_teórica) / σ)`

- **Láser real** (`parse_laser_data()`): `HAL.getLaserData()` da 180 lecturas, una por grado, con el frente en el índice 90; el ángulo de cada rayo respecto al frente es `i - 90` grados. Las lecturas sin eco (`inf`) se sustituyen por el alcance máximo y todas se recortan a `MAX_RANGE = 4 m`.
- **Láser teórico** (`cast_ray()`): desde la pose de la partícula se avanza por el rayo a pasos de **10 cm** hasta encontrar un píxel de pared (*ray-casting*) o llegar a `MAX_RANGE`.
- **Submuestreo**: no se comparan los 180 rayos, sino **18** (uno cada 10°).
- **Distancia**: como en las diapositivas, la **distancia Manhattan** entre los dos láseres, dividida entre 18 para que sea un error medio por rayo en metros. El peso es `w = e^(-error / 0.15)`.

Después los pesos se **normalizan** para que sumen 1. Antes se les suma `1e-300` para no dividir por 0 si todas pesaran 0.

### 7. Remuestreo por ruleta con ruido térmico
`roulette_resampling()` crea la población siguiente con el **algoritmo de la ruleta**: cada partícula ocupa en la ruleta un sector proporcional a su peso normalizado y se tiran `n` bolas (`np.random.choice(..., p=weights)`). Las partículas probables se copian varias veces y las improbables desaparecen. Así se hace la **fusión bayesiana**: la nueva población representa la probabilidad a posteriori. Con varias iteraciones las partículas se agrupan en "modos" y, cuando el robot ve algo que deshace la ambigüedad, convergen en uno solo.

Tras clonar se añade un pequeño **ruido térmico** gaussiano para que los clones de una misma partícula no queden exactamente en el mismo punto y la población siga explorando alrededor.

### 8. Número adaptativo de partículas
Es la idea de **AMCL** de las diapositivas (variar el número de partículas, como hace KLD-sampling), en versión sencilla. Antes de cada remuestreo se mide la **dispersión** de la población:

```python
spread = np.std(particles[:, 0]) + np.std(particles[:, 1])
n = int(np.clip(200 * spread, N_MIN, N_MAX))
```

- **Perdido**: las partículas están repartidas por varias habitaciones, `spread` es de varios metros y se usan hasta `N_MAX = 1750` partículas para cubrir todas las hipótesis.
- **Localizado**: la nube está concentrada (`spread` de pocos centímetros) y se baja hasta `N_MIN = 125`.

### 9. Degeneración y robot secuestrado
Las diapositivas avisan de que *"la representación muestreada a veces degenera"*: la población converge en un sitio equivocado (la casa tiene zonas parecidas) o el robot es **secuestrado** (*kidnapped robot problem*). En los dos casos ninguna partícula encaja con el láser.

Se detecta mirando el **mejor peso sin normalizar**: si durante **5 actualizaciones seguidas** incluso la mejor partícula tiene un peso menor que `e^(-0.5 / 0.15)` (es decir, un error medio de más de **0.5 m** por rayo), se considera que la población ha degenerado y se **reinicia** con `N_MAX` partículas al azar por todo el mapa.

> [!NOTE]
> Se esperan 5 actualizaciones y no una sola para que una lectura mala aislada (por ejemplo, un rayo que pasa por una puerta o una zona donde el mapa no coincide con el mundo) no tire una población que estaba bien localizada.

### 10. Peso matemático y peso visual
Internamente los pesos se normalizan para sumar 1, que es lo que necesita la ruleta. Pero el visor del ejercicio usa el peso de cada partícula como su **opacidad**, así que con pesos de `1/1750` las partículas serían casi invisibles. Por eso, antes de llamar a `WebGUI.showParticles()`, se hace una **copia** de las partículas con el peso fijado a `1.0`.

### 11. Movimiento del robot
El movimiento es el más sencillo posible: el robot **avanza** a 0.4 m/s y, si el láser ve algo a menos de **0.75 m** en los ±60° de delante, **gira en el sitio** a 0.5 rad/s hasta que tiene el paso libre. 

Moverse es imprescindible: el filtro solo se actualiza con movimiento, y es al recorrer varias zonas cuando se deshacen las ambigüedades.

## Resultado

En el vídeo se muestran dos casos: localización básica (dos ejemplos en el que el algoritmo es rápido, donde se completa en aproximadamente 10 segundos y otro ejemplo más lento con menos partículas) y secuestro (verificando su robustez ante este caso).

### Vídeo de la solución:

[![P6: Localización de un robot usando el algoritmo de MonteCarlo adaptativo - YouTube](https://res.cloudinary.com/marcomontalbano/image/upload/v1797507201/video_to_markdown/images/youtube--APo5y31UGTw-c05b58ac6eb4c4700831b2b3070cd403.jpg)](https://www.youtube.com/watch?v=APo5y31UGTw "P6: Localización de un robot usando el algoritmo de MonteCarlo adaptativo - YouTube")

## Conclusión
La solución localiza al robot en la casa con un **filtro de partículas** que sigue los ingredientes de las diapositivas: un **modelo de movimiento** basado en el incremento de la odometría con ruido gaussiano, un **modelo de observación** que compara 18 rayos del láser real con el láser teórico de cada partícula (*ray-casting* sobre el mapa y distancia Manhattan con `e^(-error/σ)`), y el **algoritmo de la ruleta** con ruido térmico para generar cada población. El **reinicio** cuando ni la mejor partícula encaja le permite recuperarse de convergencias equivocadas y secuestros, y el **número adaptativo** de partículas reduce el coste una vez localizado.


El ajuste de parámetros (`σ = 0.15` del modelo de observación, número de rayos, alcance máximo, paso del ray-casting, ruido del movimiento y del remuestreo, umbral de 0.5 m y 5 iteraciones para detectar la degeneración, factor 200 y límites del número de partículas, distancias mínimas para actualizar y velocidades del robot) se hizo de forma **empírica**.
