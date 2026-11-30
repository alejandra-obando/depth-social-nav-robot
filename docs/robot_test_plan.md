# Plan de pruebas en el robot real

Para las corridas del main integrado, seguir el [protocolo A–D con captura](../pruebas_robot/README.md). Los pasos de diagnóstico de la base que publican directamente en /cmd_vel se ejecutan por separado, con el controlador detenido.

Cómo comprobar, paso a paso, que el control convencional funciona en el robot: primero cada pieza sola (cada
cámara por separado), luego juntándolas, hasta la prueba completa del examen. **No se pasa al paso siguiente
hasta que el anterior cumple su criterio.** Al final hay una tabla para anotar los resultados.

Qué hace cada pieza: [`conventional_control.md`](conventional_control.md). Instalación y comandos de referencia:
[`../software/README.md`](../software/README.md).

## Antes de empezar

**Seguridad (igual que en el segundo parcial):** no hay parada física. En toda prueba con el robot en el suelo,
una persona junto al interruptor de la batería, espacio despejado y velocidades bajas. Parada por software desde
cualquier shell de la Pi:

```bash
ros2 topic pub --once --qos-durability transient_local /parada std_msgs/msg/Bool "{data: true}"    # parar
ros2 topic pub --once --qos-durability transient_local /parada std_msgs/msg/Bool "{data: false}"   # reanudar
```

**Material:** cinta métrica, cinta de enmascarar para marcar el suelo, los ocho tags impresos
(`docs/tags/apriltags_todos_A4.pdf`, tag36h11, con margen blanco; medir el cuadrado negro con regla):

| IDs | Dónde | Cuadrado negro |
|---|---|---|
| 0 y 4 | atrás de la pantorrilla izquierda y derecha (los ve la D415, fase 1) | 8 cm |
| 1 y 5 | pecho, lado izquierdo y derecho (los ve la C270, fase 2) | 12 cm |
| 2 y 6 | esquina de partida: pared izquierda y pared derecha | 15 cm |
| 3 y 7 | esquina de llegada: pared izquierda y pared derecha | 15 cm |

"Pared izquierda / derecha" es parado en la sala **mirando hacia el rincón**. Cada tag de esquina va pegado
plano en su pared, con el centro a ~30 cm del rincón (`corner_tag_offset`) y a ~0,40 m del suelo. Una caja de cartón, una pila de 10 cm (o algo así de bajo), el
bafle conectado a la Pi.

**Dos terminales en el PC:**
- **PC:** en la carpeta del repo (`~/depth-social-nav-robot`).
- **Pi:** `ssh wallens@<ip de la Pi>` y luego, en cada shell nueva, `source ~/wallens/scripts/ros-env.sh`.

En la Pi, para no repetir la ruta del archivo de parámetros:

```bash
P=~/ros_ws/install/bringup/share/bringup/config/social_nav.yaml
```

Los parámetros se cambian en el PC (`software/src/bringup/config/social_nav.yaml`) y se llevan a la Pi con
`software/scripts/deploy.sh`. Así lo que se mide queda guardado en el repo.

---

## Paso 0 · En el PC: el código está bien

```bash
cd software/src && ../../.venv/bin/python -m pytest -q && cd ../..
.venv/bin/python -m simulation.run_conventional --scenario full --seed 0
```

**Pasa si:** todos los tests pasan y la corrida termina con `phase1_completed` y `phase2_completed` en `true`.

## Paso 1 · Instalar en la Pi

Solo la primera vez (detalle en `software/README.md`, "On the robot"):

```bash
# PC
WALLENS_IP=<ip> software/scripts/deploy.sh --no-tests
# Pi
sudo ~/social_nav/scripts/install-pi.sh deps
~/social_nav/scripts/install-pi.sh
```

**Pasa si:** `ros2 pkg executables bringup` lista `social_nav_node`, `speaker_node`, `sensor_check` y `make_voice`;
`ls -l /dev/cam_rear` existe con la C270 conectada; `ls ~/.config/social_nav/voice/` tiene 8 archivos `.wav`.

## Paso 2 · La base del segundo parcial

### 2a. Servicio y tópicos

```bash
systemctl is-active wallens                   # active
ros2 topic hz /scan                           # >= 5 Hz
ros2 topic hz /odometry/filtered              # >= 20 Hz
```

### 2b. Huella sin pinza en el freno

Copiar el `footprint` de `software/config/footprint_no_gripper.yaml` a
`ros/wallens_safety/config/wallens_safety.yaml` **y** a `ros/wallens_nav/config/nav2.yaml` del repo wallens
(su test compara los dos), desplegar con su `scripts/desplegar.sh` y reiniciar `wallens`.

**Pasa si:** con una caja a 0,5 m al frente, esta orden **no** llega a tocarla (frena ~15 cm antes):

```bash
ros2 topic pub -r 10 --times 100 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

### 2c. Odometría (Fase 0 del plan del parcial)

Marcar el punto de partida en el suelo. Avanzar 2 m (0,10 m/s durante 20 s) y medir con la cinta; luego un
giro de 180° (0,5 rad/s durante ~6,3 s). Repetir 3 veces.

```bash
ros2 topic echo --once /odometry/filtered | grep -A3 "position:"      # antes y después
ros2 topic pub -r 10 --times 200 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}}"
ros2 topic pub -r 10 --times 63 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
```

**Pasa si:** en las 3 corridas, la diferencia entre la cinta y la odometría es ≤ 5 cm y ≤ 3°. Si el giro patina,
bajar la velocidad de giro (`omega_max`) y la aceleración del driver.

## Paso 2b · Calibrar la odometría (si la prueba 2 no da)

```bash
# Pi, con el servicio wallens activo; robot en el suelo mirando a una pared a 1-5 m, nadie delante
ros2 run bringup calib_moves --ros-args --params-file $P -r __node:=social_nav_node
```

En `move>` se escribe el movimiento y el robot lo hace solo, despacio, hasta que la odometría dice que llegó:
`50` (50 cm adelante), `-50` (atrás), `g 90` (gira 90° a la izquierda), `g -90` (derecha), `50 90` (las dos
cosas). Luego pregunta lo que dice la **cinta**: escribir el número, **Enter** para usar lo que midió el LiDAR,
o `-` para saltarlo. `r` muestra el resumen, `q` termina. Todo queda en `~/calib/calib_<fecha>.csv`.

Una tanda útil (10 min): `20`, `50`, `100`, `150` adelante y atrás; `g 45`, `g 90`, `g 180`, `g 360` a cada
lado. Para los giros, Enter (LiDAR) suele bastar; con cinta: una línea en el suelo pegada al costado del robot y
medir el ángulo final con un transportador o la app de nivel del celular.

El resumen dice cuánto se equivoca la odometría y propone valores nuevos para `wallens_driver.yaml` del repo
wallens (`wheel_radius`, `k_left` para que vaya recto, `wheel_separation`). Si el ángulo de
`odometry/filtered` está mal, el problema es el IMU, no las ruedas. Mandarle a Claude el CSV y el resumen
antes de cambiar nada; los valores se copian a la Pi igual que la huella (scp + colcon build de
`wallens_driver` + reiniciar wallens).

## Paso 3 · LiDAR visto por nuestro código

```bash
ros2 run bringup sensor_check --ros-args -p check:=lidar --params-file $P -r __node:=social_nav_node
```

1. Caja a 0,5 m **al frente** → la línea `front:` dice el punto más cercano ~0,5 m a **~0°**.
2. Caja a la **izquierda** → ángulo **positivo** (~+90°); a la derecha, negativo.
3. Robot a ~1 m de una **esquina** de la sala, mirándola → `corners:` muestra una esquina a ~1,4 m con paredes
   a ~90°.

**Pasa si:** las tres coinciden. Si el ángulo sale al revés o girado, revisar `lidar.yaw` / `lidar.reversed`
en el YAML (deben coincidir con el TF `base_link -> base_laser` del segundo parcial).

## Paso 4 · Medir y anotar la posición de las cámaras

Con la cinta, desde el **centro del eje de las ruedas** (x hacia adelante, y a la izquierda) y la **altura desde
el suelo**; la inclinación con un transportador o el nivel del celular. Anotar en `social_nav.yaml`:
`front_camera`, `depth_camera` (D415, la misma montura) y `rear_camera` (C270, `yaw: 3.14159` porque mira hacia
atrás; `pitch` positivo = mira hacia arriba). Medir también `start_to_corner`: distancia de la posición de
salida del robot a la esquina de partida, y `corner_tag_offset`: del rincón al centro de cada tag de esquina, a lo
largo de su pared (~0,30 m; los cuatro a la misma distancia). Desplegar (`software/scripts/deploy.sh`).

## Paso 5 · D415 color sola (tags de las pantorrillas, ID 0 y 4)

```bash
# Pi, terminal 1: solo los drivers de las cámaras, sin controlador
ros2 launch bringup social_nav.launch.py controller:=false
# Pi, terminal 2
ros2 topic hz /d415/color/image_raw                             # ~15 Hz
ros2 run bringup sensor_check --ros-args -p check:=front --params-file $P -r __node:=social_nav_node
```

Debe decir `calibrated` al arrancar: la D415 trae su calibración de fábrica. Una persona con los tags **atrás de
las pantorrillas** (ID 0 izquierda, ID 4 derecha, ~0,30 m del suelo) se pone delante, de espaldas al robot, y se
mide con la cinta desde el **borde delantero** del robot:

| Distancia real al borde | 0,7 m | 1,0 m | 1,5 m | 2,0 m |
|---|---|---|---|---|
| `from the front edge` | | | | |

Luego, a 1 m: un paso a la izquierda → `bearing` positivo; a la derecha → negativo. Probar también caminando
despacio: al dar el paso una pierna tapa a la otra, y basta con que se vea uno de los dos tags.

**Pasa si:** error ≤ 5 cm hasta 1,5 m y ≤ 10 cm a 2 m; el signo del ángulo es el correcto; al menos un tag se
sigue viendo caminando. Si a 1,5 m los tags de 8 cm se pierden a menudo, probar `tag_decimate: 1.0`. Si la distancia tiene un error fijo, corregir `front_camera.x`; si la altura (`height`) sale
muy distinta de 0,30 m, revisar `z` y `pitch`.

**Tags de las esquinas (ID 2 y 6, 3 y 7), con la misma cámara.** Pegar los dos tags de una esquina, cada uno en
su pared (ver la tabla del material), y poner el robot sobre la diagonal, de frente al rincón, a 4, 3, 2 y 1 m.
**Pasa si:** salen los dos IDs con la distancia correcta (±10 cm hasta 2 m), y anotar desde qué distancia los
detecta. Cerca pueden salirse de la imagen: es normal, el robot ya guardó dónde está la esquina.

## Paso 6 · C270 sola (tags del pecho, ID 1 y 5)

```bash
# con el launch del paso 5 todavía corriendo
ros2 topic hz /c270/image_raw                                    # ~15-30 Hz
ros2 run bringup sensor_check --ros-args -p check:=rear --params-file $P -r __node:=social_nav_node
```

La persona se pone **detrás** del robot, de frente a él, con los dos tags del pecho (ID 1 a su izquierda, ID 5 a
su derecha) a **~1,10 m del suelo**:

| Distancia real al borde trasero | 0,7 m | 1,0 m | 1,2 m | 1,5 m |
|---|---|---|---|---|
| `from the rear edge` | | | | |

La C270 no trae calibración: el nodo usa `rear_camera.fovy_deg` (34,7°, el valor nominal). Si las distancias
tienen todas el mismo error en porcentaje, ajustar ese valor: si el programa mide `d_prog` cuando la cinta dice
`d_real`, el nuevo valor es `2·atan(tan(fovy/2) · d_prog / d_real)`. Ejemplo: mide 1,10 m cuando son 1,00 m con
34,7° → `2·atan(tan(17,35°) · 1,10) ≈ 37,9°`.

**Pasa si:** error ≤ 5 cm entre 0,7 y 1,5 m, y signos de `bearing` correctos (para la cámara trasera, la
izquierda **del robot**).

## Paso 7 · D415 profundidad: obstáculos bajos

```bash
ros2 run bringup sensor_check --ros-args -p check:=depth --params-file $P -r __node:=social_nav_node
```

1. Sin nada delante → `no low obstacle points` (el suelo no debe aparecer como obstáculo).
2. Pila de 10 cm a 0,6 m al frente → puntos a ~0,6 m y ~0°.
3. La misma pila en el paso 3 (`check:=lidar`) → el LiDAR **no** la ve (está a 16 cm). Por eso hace falta esta cámara.

**Pasa si:** las tres se cumplen. Si el suelo aparece como obstáculo, revisar `depth_camera.z` y `pitch`.

## Paso 8 · Las dos cámaras a la vez: CPU y temperatura

Con el launch del paso 5 y un `sensor_check` de cada cámara corriendo:

```bash
top -b -n 1 | head -15
cat /sys/class/thermal/thermal_zone0/temp            # milésimas de °C
```

**Pasa si:** las imágenes siguen a su frecuencia (`ros2 topic hz`), la CPU total < ~80 % y la temperatura < 75 °C.
Si se pierden plazos, revisar la carga antes de autorizar movimiento. El control integrado requiere profundidad vigente.

## Paso 9 · El bafle solo

```bash
aplay -L                                              # bafle en el jack de la Pi: plughw:CARD=Headphones,DEV=0 (speaker_node.device)
aplay -D plughw:CARD=Headphones,DEV=0 ~/.config/social_nav/voice/corner.wav
# o con el nodo:
ros2 run bringup speaker_node --ros-args --params-file $P
ros2 topic pub --once /social_nav/alert std_msgs/msg/String "{data: start}"     # y lost, found, corner, guide, wait, done, obstacle
```

**Pasa si:** se oyen las 8 frases, y se entienden con los motores girando (robot levantado, paso 10) a 2 m. Si
la voz de espeak-ng no se entiende, grabar las frases propias con el mismo nombre de archivo (`arecord -f S16_LE
-r 22050 -c 1 lost.wav`).

## Paso 10 · Todo junto, en seco: las ruedas no se mueven

```bash
# Pi, terminal 1: cámaras + controlador + bafle; la velocidad va a cmd_vel_dry, que nadie escucha
ros2 launch bringup social_nav.launch.py dry_run:=true
# Pi, terminal 2 y 3
ros2 topic echo /social_nav/state
ros2 topic echo /cmd_vel_dry
```

Con el robot quieto y una persona con los tags:

| Qué hace la persona | Qué debe pasar |
|---|---|
| Nada visible al principio | Estado `FOLLOW`, `v = 0`: espera al tag. |
| Se pone de espaldas a 1,5 m | Dice "Guíame"; `linear.x > 0`. |
| A 0,9 m del centro del robot (~0,75 m del borde) | `linear.x` ≈ 0. |
| Se corre a la izquierda | `angular.z > 0`. |
| Se tapa el tag 1 s | Pasa a `LOST`, `v = 0`, dice "Espera. No veo"; al destaparlo, "Te encontré" y `FOLLOW`. |
| Mantiene tapado el tag 10 s | La salida final mantiene `linear.x = angular.z = 0` mientras falta el tag. |

**Pasa si:** se cumple toda la tabla. La fase 2 no se puede probar en seco: la odometría no cambia si el robot
no se mueve.

## Paso 11 · Seguir en un pasillo (fase 1 real)

Robot en el suelo, persona junto al interruptor. Desde el PC:

```bash
software/scripts/start.sh            # arranca y guarda la pose de salida
ssh wallens@<ip> journalctl -u social-nav -f
software/scripts/stop.sh             # para
```

1. La persona camina recto por un pasillo de 5 m a paso lento, se detiene, sigue.
2. Gira suave a un lado y al otro.
3. Se tapa el tag con la mano 2 s mientras camina.
4. Otra persona cruza entre el robot y ella.

**Pasa si:** el robot la sigue a ~0,9 m sin tocarla, frena cuando no ve el tag y la reencuentra sola, la
distancia nunca pasa de 1,5 m desde el borde y ninguna pérdida dura más de 5 s. Esta es la condición de salida
de la Fase 1 del plan del parcial.

## Paso 12 · Esquina lejana y cambio de fase

En un rincón con dos paredes y los tags ID 3 (pared izquierda) e ID 7 (pared derecha): la persona camina hacia
la esquina y se detiene cerca de ella (aunque tape un tag, el otro se ve por el costado; si tapa los dos, la
esquina la reconoce solo el LiDAR). Repetir sin el tag
para probar el respaldo del LiDAR.

**Pasa si:** con el robot a menos de 1,8 m de la esquina dice "Llegamos a la esquina. Hazte a un lado, por
favor"; la persona se corre ~1 m a un lado, junto a una pared, y el robot avanza solo hacia el rincón. Con el
**borde delantero a ~0,7 m del rincón** (medir con la cinta; se pide ≤ 0,8 m) dice "Fase uno completa. Ahora te
guío de regreso", espera 3 s, gira hacia la salida (la persona se pone detrás de él), y **no avanza** hasta ver el tag del pecho con la C270; entonces dice
"Sígueme". Que no confunda con una esquina dos cajas puestas en ángulo en medio del camino.

## Paso 13 · Guiar de regreso (fase 2)

Desde el paso 12, la persona camina detrás del robot hasta la salida, con los tags ID 2 y 6 en la esquina de
partida. El robot corrige con ese tag el error acumulado de la odometría.

1. Una vez se queda quieta 3 s y se aleja a más de 1,2 m → el robot espera ("Te espero") y sigue cuando ella se
   acerca ("Te encontré").
2. El robot llega a la zona de salida → "Llegamos. Fin del recorrido".

**Pasa si:** nunca la deja a más de 1,5 m y termina en la zona de la esquina de salida (anotar la distancia a la
marca de salida). Si termina lejos, medir mejor `start_to_corner` y `corner_tag_offset` (paso 4).

## Paso 14 · Obstáculos

Repetir los pasos 11 a 13 con: dos pilas de 10 cm en el camino, un maletín, y otra persona que cruza.

**Pasa si:** sin choques; la persona guía puede rodear los obstáculos y el robot los rodea también.

## Paso 15 · Ensayo completo cronometrado

En 7×7 m o lo más parecido (pasillo largo + rincón con dos paredes), con obstáculos y terceros caminando,
**como en el examen**: un solo arranque con `start.sh`, sin tocar el PC después.

**Pasa si:** ida y vuelta completas en menos de 20 min, sin choques, sin pérdidas de más de 5 s, distancia
≤ 1,5 m, señal de fin de fase audible. Repetir al menos 3 veces seguidas.

---

## Registro de resultados

| Paso | Fecha | ¿Pasa? | Valores medidos / qué se cambió |
|---|---|---|---|
| 0 · Código en el PC | | | |
| 1 · Instalación | | | |
| 2 · Base (freno, odometría) | | | |
| 3 · LiDAR | | | |
| 4 · Posición de las cámaras | | | |
| 5 · D415 color | | | |
| 6 · C270 | | | |
| 7 · Profundidad | | | |
| 8 · CPU y temperatura | | | |
| 9 · Bafle | | | |
| 10 · En seco | | | |
| 11 · Seguir | 2026-11-29 | PASA (observación del operador) | Cinco recuperaciones autónomas, la más larga de 2,49 s en LOST. Antes de la salida lateral se midieron 0,81–0,82 m al borde delantero. Al salir la persona del campo de visión, el robot permaneció 11,9 s en LOST hasta detener el servicio, con avance ordenado de 0 m/s durante la pérdida. En ese intervalo la cámara no pudo medir la separación máxima. |
| 12 · Esquina y cambio de fase | | | |
| 13 · Guiar de regreso | | | |
| 14 · Obstáculos | | | |
| 15 · Ensayo completo | | | |

## Si algo falla

| Síntoma | Dónde mirar |
|---|---|
| `sensor_check` se queda en "waiting for data" | `ros2 topic list`: el nombre del tópico de la cámara no coincide con `topics.*` del YAML. |
| El tag no se detecta | Tag arrugado o con reflejos; margen blanco cortado; más de ~2,5 m; mucha inclinación. |
| La distancia del tag tiene un error fijo | Posición de la cámara (`x`) mal medida. |
| La distancia del tag tiene un error en porcentaje | Calibración: `fovy_deg` (C270), o el tamaño del tag en el YAML: `back_tag_size` 0,08, `chest_tag_size` 0,12, `corner_tag_size` 0,15 (¿el cuadrado negro impreso mide eso?). |
| El robot no se mueve aunque el estado es `FOLLOW` | `/parada` activa; el freno ve algo (`/freno_obstaculo`); batería baja (`/battery_state`). |
| No se oye nada | `speaker_node.device` vacío o mal (`aplay -L`); `journalctl -u social-nav` dice "aplay not found". |
| El robot gira al revés | Signo del LiDAR (paso 3) o `yaw` de la cámara (paso 4). |
