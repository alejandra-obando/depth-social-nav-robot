# Prueba: AprilTag 3 vs. centroide

Compara los dos métodos de detección **sobre las mismas imágenes** y guarda todo automáticamente.

| Método | Cómo funciona | Qué entrega |
|---|---|---|
| **AprilTag 3** (el que usa el robot hoy) | Busca cuadriláteros, lee el código interno y calcula la pose con las 4 esquinas y el tamaño (21 cm) | ID del tag, distancia y ángulo |
| **Centroide** (`centroid_detector.py`) | Umbral de Otsu → manchas oscuras → se queda con la mancha cuadrada más grande → centroide y tamaño aparente | Distancia y ángulo, **sin ID** |

El código: `software/src/perception/perception/centroid_detector.py`,
`software/src/bringup/bringup/detector_compare.py` (cálculos) y
`software/src/bringup/bringup/compare_detectors.py` (el programa).

## Cómo correrla

**En la Pi** (con las cámaras encendidas, como en la prueba de cámaras):

```bash
source ~/wallens/scripts/ros-env.sh
ros2 run bringup compare_detectors --source front     # D415;  --source rear para la C270
```

**En el PC sin ROS**, con una cámara conectada por USB (0 = primera cámara):

```bash
cd ~/depth-social-nav-robot/software
PYTHONPATH=src/perception:src/bringup ../.venv/bin/python -m bringup.compare_detectors --camera 0 --fovy 42 --show
```

`--show` abre una ventana con lo que detecta cada método (verde = AprilTag, rojo = centroide).
`--frames 60` cambia cuántas imágenes se toman por estación.

## Estaciones (≈ 10 min)

Pon el tag pegado a una caja o silla, a la altura de la cámara, de frente a ella. Mide con la cinta
**desde el lente**: distancia hacia adelante y, si lo corres, cuánto hacia el lado (+ izquierda, − derecha).
Escribe cada línea en `station>` y no muevas nada hasta que termine (unos segundos).

| # | Escribe | Qué prueba |
|---|---|---|
| 1-6 | `0.5`, `1`, `1.5`, `2`, `3`, `4` | Alcance y error de distancia |
| 7-8 | `2 0.5 lado izq`, `2 -0.5 lado der` | Ángulo |
| 9 | `1.5 0 girado 45` | Tag girado 45° respecto a la cámara |
| 10 | `1.5 0 tapado` | Una mano tapando una esquina del tag |
| 11 | `2 0 poca luz` | Luz apagada o persianas cerradas |
| 12 | `nada` | Sin tag, escena vacía |
| 13 | `nada mochila negra` | Sin tag, con un objeto oscuro (mochila, pantalla) |
| 14 | `nada persona ropa oscura` | Sin tag, una persona con ropa oscura |
| 15 | `2 0 con objeto oscuro` | El tag **y** un objeto oscuro más grande al lado |

`r` muestra la tabla hasta el momento; `q` termina. Si te equivocas en una estación, escribe una
nota que lo diga (por ejemplo repítela con `1.5 0 repetida`) y descártala al analizar.

## Qué se guarda

En `~/deteccion/compare_<fecha>/`:

- `frames.csv`: una fila por imagen y método (detectó, ID, distancia, ángulo, centroide en píxeles, tiempo en ms).
- `summary.csv` y `summary.txt`: una fila por estación y método, y la tabla final.
- `stNN.jpg`: una imagen por estación con las dos detecciones dibujadas (sirve para el informe).

Para traerlo al PC desde la Pi: `scp -r wallens@<ip>:~/deteccion ~/`

## Cómo decidir

| Columna | Qué significa | Mejor |
|---|---|---|
| `detected (tag)` | % de imágenes con el tag a la vista en que lo encontró | alto |
| `false det. (no tag)` | % de imágenes **sin** tag en que dijo que había uno | 0 % |
| `dist err` | error medio de distancia contra la cinta | bajo |
| `jitter` | cuánto salta la distancia entre imágenes con todo quieto | bajo |
| `angle err` | error medio del ángulo | bajo |
| `time` | ms por imagen en la máquina donde corrió (correrla en la Pi y en el PC) | bajo |
| `ambig %` | (centroide) imágenes con más de un cuadrado oscuro candidato | 0 % |

El centroide es mucho más rápido, pero **no tiene ID**: no distingue el tag de la espalda del pecho ni
de las esquinas, y cualquier cuadrado oscuro puede tomarse por el tag. Las estaciones 13-15 muestran
cuánto importa eso en la sala real.
