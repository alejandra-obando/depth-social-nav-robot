# Arquitectura v2: Seguimiento + Navegación

Plan acordado el 2026-11-30 para el parcial final (ver `docs/exam_rules.md`).
Este documento es el **contrato** entre los dos equipos: Seguimiento (Sebastián) y
Navegación (Alejandra y María Alejandra). Cada equipo implementa contra él sin depender
del interior del otro.

## 1. Idea general

Dos procesos producen comandos de velocidad `(vx, w)`. Un **árbitro** decide cuál llega a
los motores, con **navegación por encima de seguimiento**. Un **estado global** independiente
de ROS dice siempre en qué está el robot, y una **FSM** gestiona las transiciones a partir de
eventos.

ROS se usa **solo para lo necesario**: driver, EKF, LiDAR, `freno_lidar` y la salida `cmd_vel`.

```
            ROBOT (Raspberry Pi 4)                                PC
 ┌──────────────────────────────────────────────┐       ┌──────────────────────────┐
 │ robot_core  (un proceso, Python puro)        │       │ seguimiento              │
 │                                              │  TCP  │  - AprilTag (tags.yaml)  │
 │  cámaras (directo, sin ROS) ──► emisor ──────┼──────►│  - Kalman persona (odom) │
 │                                FRAME/STATE   │       │  - control FOLLOW/LOST   │
 │  servidor TCP ◄──────────────────────────────┼───────┤  CMD / EVENT             │
 │       │                                      │       └──────────────────────────┘
 │       ▼                                      │
 │  EstadoGlobal ◄── FSM ◄── eventos            │
 │       │                                      │
 │  Navegacion.tick() ──► modo/v_max/cmd/evts   │
 │       │                                      │
 │  Árbitro ──► adaptador ROS ──► cmd_vel ──────┼──► freno_lidar ──► cmd_vel_safe ──► wallens_driver
 │       ▲                                      │
 │  adaptador ROS ◄── scan, odometry/filtered, profundidad D415
 └──────────────────────────────────────────────┘
```

## 2. Infraestructura que siempre corre (no se toca)

- `wallens_driver` (límites 0.19 m/s y 1 rad/s; se detiene 0.25 s después del último comando).
- EKF (`odometry/filtered`), LiDAR LD19 y `freno_lidar`.
- La calibración de odometría (`docs/calibration/`) sigue siendo válida. Pendientes: medir
  giros (`wheel_separation`) y confirmar `wheel_radius` 0.0360 → 0.0372.

## 3. Robot: proceso `robot_core`

- Un solo proceso Python con **un adaptador ROS mínimo**:
  - Suscribe: `scan`, `odometry/filtered` y la profundidad de la D415 (o la lee directo).
  - Publica: `cmd_vel`.
- Código en `software/robot_core/` (ver su README).
- El dominio (`core/`) es Python puro **sin imports de `rclpy`**: estado global, FSM,
  árbitro y la interfaz de navegación. Se puede testear sin robot.
- Las cámaras **no** las abre `robot_core`: las abre `cam_streamer` (C++, §4), que le pasa
  la profundidad de la D415 por un socket Unix local y recibe qué cámara enviar.
- Lazo principal a **20 Hz**.
- Se reutiliza lo existente donde aplique: `state_machine.py`, `vfh.py`, `controllers.py`,
  `obstacle_map.py`, `corner_detector.py`.

## 4. Streamer C++ y protocolo robot ↔ PC

En el robot hay **dos procesos**:
- **`cam_streamer` (C++)**: dueño exclusivo de las cámaras. No usa ROS ni OpenCV.
  - librealsense2 para la D415, con color en **YUYV** (el plano Y es el gris, sin conversión).
  - **V4L2 directo** (mmap) para la C270, también en YUYV.
  - **libturbojpeg** (NEON) para comprimir en gris.
  - Se compila en la Pi con CMake como parte de `deploy.sh`.
- **`robot_core` (Python)**: FSM, estado, árbitro, navegación y control.

Hay dos conexiones TCP hacia el PC, más un socket Unix local entre los dos procesos del robot:

| Canal | Extremos | Mensajes |
|---|---|---|
| **video** (TCP) | `cam_streamer` → PC | `HELLO` (intrínsecos de las cámaras), `FRAME` |
| **control** (TCP) | `robot_core` ↔ PC | `STATE`, `CMD`, `EVENT` |
| **local** (socket Unix) | `cam_streamer` ↔ `robot_core` | profundidad D415 (424×240 a 6 fps) hacia `robot_core`; `CAM_SELECT` (cámara y fps según la FSM) hacia el streamer |

Con dos conexiones, un cuadro grande en tránsito nunca retrasa un `CMD`.
Cada mensaje lleva un encabezado `[tipo:u8][len:u32]` seguido del payload.

| Tipo | Canal | Contenido |
|---|---|---|
| `HELLO` | video | intrínsecos de las cámaras y versión |
| `FRAME` | video | `cam_id`, `frame_id`, `t_captura` (`CLOCK_MONOTONIC` de la Pi), JPEG en gris |
| `STATE` | control | snapshot del estado global (ver §5) más el **historial de odometría** de los últimos ~1 s (20 Hz, con sellos del mismo reloj monotónico) |
| `CMD` | control | `vx`, `w`, `t_captura` del cuadro usado |
| `EVENT` | control | evento de seguimiento (ver §6) |

El PC **interpola** la pose `odom` en el `t_captura` de cada cuadro a partir del historial de
`STATE`. Así el C++ no necesita odometría ni ROS.

### Formato del canal de control (TCP **5601**, `robot_core` es el servidor)

Gemelos: `software/pc/protocolo.py` y `software/robot_core/protocolo.py` (una prueba comprueba que
coinciden). Encabezado little-endian `[tipo:u8][len:u32]`; payload **JSON UTF-8** sin `NaN` ni
infinitos. Los `t_*_ns` son `CLOCK_MONOTONIC` de la Pi en nanosegundos.

`STATE` (3), robot → PC, 20 Hz:

```json
{"v": 1, "seq": 812, "t_ns": 3991687094862,
 "fsm": {"estado": "FOLLOW", "previo": "LOST", "t_en_estado": 3.2, "congelado": false},
 "autoridad": "SEGUIMIENTO",
 "persona": {"x": 1.21, "y": 0.05, "vx": 0.1, "vy": 0.0, "edad": 0.05, "rol": "persona_espalda", "predicha": false},
 "esquinas": {"inicio": null, "lejana": null, "inicio_vista": false, "lejana_vista": false, "fase": 1},
 "seguridad": {"modo": "PASS", "v_max": null, "motivo": ""},
 "salud": {"edad_cmd": 0.03, "edad_odom": 0.06, "edad_scan": 0.02, "edad_profundidad": 0.09,
           "edad_navegacion": 0.0, "latencia_ms": 27.9, "enlace_caido": false},
 "cmd_final": {"vx": 0.12, "w": -0.05, "origen": "SEGUIMIENTO"},
 "odom": [[3991637094862, 0.0002, 0.0, -1.80122], ["... ~1.2 s, el más nuevo al final"]]}
```

- `persona` es `null` hasta que el PC la ve. `edad` en segundos desde la última detección.
- `cmd_final.origen`: `SEGUIMIENTO`, `NAVEGACION`, `FSM`, `OVERRIDE`, `STOP`, `enlace`, `sin_odom`
  o `navegacion_muda`.

`CMD` (4), PC → robot, **uno por cuadro recibido** (también `(0, 0)`: es la señal de vida del enlace):

```json
{"vx": 0.12, "w": -0.05, "t_captura_ns": 3991650000000, "persona": null}
```

`persona` (mismo objeto que en `STATE`) es como llega `estado.persona` a navegación.

`EVENT` (5), PC → robot:

```json
{"evento": "PERSONA_PERDIDA", "t_captura_ns": 3991650000000, "datos": {}}
```

Para `ESQUINA_VISTA`, `datos` = `{"rol": "esquina_lejana", "x": 4.9, "y": 0.1}` (en `odom`).

Descartes en el robot: un `CMD` con más de **500 ms** desde la captura (o sellado en el futuro) no
mueve nada ni cuenta como enlace vivo; un `EVENT` de más de **1 s** se ignora; solo se aceptan
eventos de seguimiento. El PC repite el evento mientras el estado de la FSM no concuerde con lo que
ve, así que un evento perdido en un corte se recupera.

Reglas:
- Imagen en **gris, 640×480, JPEG con calidad 50**. Si la latencia sigue alta, se baja a 320×240.
- **Solo el último cuadro**: si el socket está ocupado, el emisor descarta el cuadro viejo.
  Nunca se encola.
- **Sin sincronizar relojes**: el robot calcula la edad del `CMD` como `ahora − t_captura`
  con su propio reloj.
- El PC usa la pose `odom` interpolada en `t_captura` para poner a la persona en marco `odom`,
  así el movimiento del robot durante el viaje del cuadro no ensucia el Kalman.
- La profundidad **nunca** sale del robot.
- `--grabar` en el PC guarda cuadros, odometría y estado a disco para repetir escenarios offline.

### Cámara activa por estado

| Estado FSM | Principal | Secundaria |
|---|---|---|
| FOLLOW, LOST, APPROACH, SIGNAL, BLOQUEADO_DINAMICO (fase 1) | D415 a 25 fps | — |
| TURN_AROUND | D415 y C270 a ~12 fps cada una | — |
| GUIDE, WAIT_PERSON, DONE | C270 a 25 fps | D415 a 3 fps (tag esquina de inicio) |

El robot elige la cámara según `estado.fsm`; el PC no lo pide.

## 5. Estado global

`dataclass` inmutable. Cada tick produce un snapshot nuevo, que se loguea y se envía al PC.

| Campo | Contenido |
|---|---|
| `fsm` | estado actual, estado previo, tiempo en el estado |
| `autoridad` | `SEGUIMIENTO`, `NAVEGACION` o `FSM` |
| `persona` | pose y velocidad en `odom`, edad, rol del tag visto, si es predicha |
| `esquinas` | poses de la esquina de inicio y la lejana, cuáles se han visto y fase |
| `seguridad` | modo de navegación (`PASS/LIMIT/STOP/OVERRIDE`), `v_max`, motivo |
| `salud` | edad del último mensaje de cada fuente, latencia del enlace TCP |
| `cmd_final` | `(vx, w)` aplicado y su origen |

## 6. FSM y eventos

- Los procesos **emiten eventos**, nunca fijan el estado. La FSM decide con su tabla de reglas.
- Si en el mismo tick llegan eventos de navegación y de seguimiento, **gana navegación**.
- Las acciones al entrar a un estado (voz) las ejecuta la FSM.

Estados: `FOLLOW, LOST, APPROACH, APPROACH_BLOCKED, SIGNAL, TURN_AROUND, GUIDE,
WAIT_PERSON, DONE, BLOQUEADO_DINAMICO`.

Eventos mínimos:
- Seguimiento: `PERSONA_VISTA`, `PERSONA_PERDIDA`, `PERSONA_LEJOS`, `PERSONA_CERCA`,
  `ESQUINA_VISTA(rol, pose)`, `PERSONA_DETRAS` (la cámara trasera la ve detrás).
- Navegación: `OBSTACULO_DINAMICO`, `OBSTACULO_LIBRE`, `ESQUINA_LIDAR(pose)`,
  `ESQUINA_ALCANZADA`, `INICIO_ALCANZADO`, `VUELTA_COMPLETA`.
- Robot: `ENLACE_CAIDO`, `ENLACE_OK`.

### Autoridad de movimiento por estado

| Estado | Quién manda `(vx, w)` |
|---|---|
| FOLLOW, LOST | Seguimiento |
| SIGNAL | FSM (voz; el robot quieto) |
| APPROACH, APPROACH_BLOCKED, TURN_AROUND, GUIDE, WAIT_PERSON, BLOQUEADO_DINAMICO | Navegación |
| DONE | nadie (0, 0) |

## 7. Árbitro: dos capas

1. **Seguridad (siempre activa, fuera de la FSM).** En el mismo tick se aplica el modo de navegación:
   - `PASS`: pasa el comando de quien tenga la autoridad.
   - `LIMIT`: `vx = min(vx, v_max)`.
   - `STOP`: `(0, 0)`.
   - `OVERRIDE`: se usa el `cmd` de navegación (por ejemplo, evasión con VFH hacia la persona).
2. **Misión (FSM).** El estado decide qué fuente tiene la autoridad (tabla de §6).

Timeouts por fuente, de **300 ms**:
- Si seguimiento no habla, su comando pasa a `(0, 0)`.
- Si navegación no habla, el robot se detiene: sin supervisor no se avanza.

Reanudación tras `OBSTACULO_LIBRE`: después de **1 s despejado**, se vuelve al estado previo,
o a LOST si la persona ya no se ve.

Caída del enlace TCP:
- A los 300 ms el robot se detiene.
- A los 2 s dice "Sin conexión" y la FSM **congela** el estado (no salta a LOST).
- Al volver el enlace, retoma donde estaba.

La vida del enlace es el último `CMD` válido, así que un corte del video (el PC deja de mandar `CMD`)
se trata igual. Antes de que se conecte el PC no hay voz ni movimiento. Además, sin odometría de
menos de 500 ms el árbitro detiene el robot.

## 8. Seguimiento (Sebastián)

- **Diccionario de tags por rol** (`tags.yaml`). El código usa roles, nunca IDs sueltos:
  ```yaml
  roles:
    persona_espalda:  {ids: [0, 4], tamano: 0.21, camara: d415}
    persona_pecho:    {ids: [1, 5], tamano: 0.21, camara: c270}
    esquina_inicio:   {ids: [2, 6], tamano: 0.21, camara: d415}
    esquina_lejana:   {ids: [3, 7], tamano: 0.21, camara: d415}
  ```
  Al arrancar se valida que ningún ID esté en dos roles. Se imprimen con `software/scripts/make_tags.py`.
- **Filtro de detecciones**: `hamming == 0` y `decision_margin >= umbral` (el umbral sale de la calibración).
  Si se ven varios tags del mismo rol, gana el de mejor margen, salvo en la persona: lleva un tag
  en cada pierna (IDs 0 y 4) y se sigue el **centro entre los dos**; si uno se esconde, el otro se
  corrige con la última separación vista.
- **Kalman** de la persona en marco `odom`, con velocidad constante.
- **FOLLOW**: distancia objetivo 0.9 m, máximo 1.5 m (regla del parcial).
  Si la distancia pasa de 1.2 m y sigue creciendo, dice "Más despacio, por favor".
- **LOST**:
  1. De 0 a 1.5 s: avanza al 50 % hacia la posición predicha.
  2. Desde 1.5 s: se detiene, dice "Te perdí, acércate por favor" (cada 5 s) y gira buscando
     **primero hacia el lado por donde se fue** (100°), luego 60° al otro y después alterna ±150°.
     El lado sale de cómo giraba el rumbo predicho por el Kalman al perderla; si no basta, del lado
     de la imagen donde estaba. Si hay evidencia, en la etapa 1 ya mira 20° más allá de la predicción.
  3. Recupera a la persona con 3 cuadros seguidos, o con un tag a menos de 1 m de la predicción.
     Dice "Te encontré" y vuelve a FOLLOW.
- **Esquina**: `ESQUINA_VISTA(rol, x, y)` cuando un tag de esquina (3 cuadros seguidos) está a menos
  de 1.8 m y la persona ya se ha visto alguna vez. Se fija el primer tag (el más cercano si hay dos) y
  se avisa su posición cada 0.2 s mientras se vea. Qué esquinas se avisan: `esquina.roles` en
  `seguimiento.yaml` (hoy las dos; **para el parcial completo dejar solo `esquina_lejana`**).
  También vale `ESQUINA_LIDAR` de navegación.
- **Persona detrás** (WAIT_PERSON): `PERSONA_DETRAS` cuando la C270 ve el tag del pecho (IDs 1 o 5) a
  menos de `esquina.detras` (1.0 estimados, ~1.6 m reales) durante 1 s. Calibración
  `20261130_194216`: detectado en el 100 % de los cuadros hasta 2 m; la distancia sale ~1.6 veces
  menor (falta confirmar el tamaño impreso del tag del pecho).
- En la fase 2 seguimiento **solo vigila** a la persona por detrás (C270) y emite
  `PERSONA_LEJOS`, `PERSONA_CERCA` y `PERSONA_PERDIDA`.

Detalles implementados (`software/pc/seguimiento.py`, parámetros en `seguimiento.yaml`):

- Las distancias se miden desde `base_link` (centro del eje de las ruedas) hasta el tag.
- Sin haber visto nunca a la persona, `(0, 0)`: no se mueve ni la busca. Se adquiere con 3 cuadros
  seguidos; la primera vez la FSM dice "Guíame".
- Se declara `PERSONA_PERDIDA` tras **0.4 s** de cuadros sin tag. Un hueco de video no cuenta.
- `PERSONA_LEJOS`: más de 1.2 m y creciendo, o más de 1.5 m. La frase se repite como mucho cada 5 s.
  `PERSONA_CERCA` al bajar de 1.1 m.
- En LOST no avanza si la predicción está a menos de 0.6 m. La velocidad predicha solo se extrapola 1.5 s.
- "Te encontré" suena en **toda** vuelta de LOST a FOLLOW, también tras una oclusión corta.
- No retrocede nunca.

## 9. Navegación (Alejandra y María Alejandra)

Contrato (Python puro):

```python
class Navegacion:
    def tick(self, scan, obstaculos_profundidad, odom, estado: EstadoGlobal) -> SalidaNavegacion: ...

@dataclass(frozen=True)
class SalidaNavegacion:
    modo: Modo               # PASS | LIMIT | STOP | OVERRIDE
    v_max: float | None      # para LIMIT
    cmd: tuple[float, float] | None  # (vx, w) para OVERRIDE o cuando navegación tiene la autoridad
    eventos: list[Evento]
```

Está en `software/robot_core/core/navegacion.py`, con un stub que siempre devuelve `PASS`. Para
integrar navegación se cambia lo que devuelve `crear_navegacion()`. `tick` recibe `Barrido`,
`Profundidad` (Z16 crudo) y `Pose` (el último dato, aunque sea viejo: revisar `t_ns`). En la FSM los
estados de navegación son **stubs**: sus transiciones se añaden en las tablas de `core/fsm.py`.

### Maniobra de la esquina (implementada, `core/maniobra.py`)

| Estado | Qué hace el robot | Voz | Sale con |
|---|---|---|---|
| FOLLOW o LOST | sigue o busca a la persona | | `ESQUINA_VISTA` |
| APPROACH | 5 s quieto; va hasta 0.5 m (`base_link` al tag) y lo mira | "Hazte a un lado" (se repite a los 22 s) | `ESQUINA_ALCANZADA` |
| SIGNAL | quieto 3 s | "Fase uno completa…" | tiempo |
| TURN_AROUND | gira 180° a la izquierda y avanza 0.5 m (odometría) | | `VUELTA_COMPLETA` |
| WAIT_PERSON | quieto, cámara trasera | "Ponte detrás de mí" cada 6 s | `PERSONA_DETRAS` |
| GUIDE | go-to-goal con VFH a la esquina de inicio (ver abajo) | "Sígueme" | `INICIO_ALCANZADO` -> DONE |
| DONE | quieto (STOP) | "Llegamos. Fin del recorrido" | |

Hasta 0.12 m/s y 0.5 rad/s. La espera de 5 s de APPROACH se cumple una sola vez: al volver de BLOQUEADO_DINAMICO no se repite.

### Grilla y bloqueo dinámico (implementado, `core/navegacion_social.py`)

Grilla LiDAR de 0.10 m en una ventana de 4×4 m; celdas estáticas (≥ 1 s ocupadas fuera del corredor)
y dinámicas (aparecen donde se habían visto libres). En FOLLOW, APPROACH y GUIDE, ≥ 2 celdas dinámicas
en el corredor frontal (0.6 m × 0.466 m; en FOLLOW apunta a la persona) emiten `OBSTACULO_DINAMICO` y
STOP → `BLOQUEADO_DINAMICO` ("Permiso, por favor" al entrar y a los 4 s). Sale con `OBSTACULO_LIBRE`
tras 0.5 s de corredor libre, o a los 8 s (`motivo: estatico`, las celdas pasan a estáticas); la FSM
vuelve al estado previo y, por seguridad, a los 10 s. Los eventos de seguimiento se ignoran mientras tanto.

### Evasión VFH y GUIDE (implementado, `core/navegacion_social.py` y `core/vfh.py`)

VFH+ en Python puro con las celdas ocupadas de la grilla (base_link), radio del robot 0.163 m + 0.10 m de margen.
- **FOLLOW**: >= 2 celdas ESTATICAS en el corredor hacia la persona (incluidas las reclasificadas a los 8 s)
  -> `OVERRIDE` con VFH hacia `estado.persona` a <= 0.12 m/s; vuelve a `PASS` tras 0.5 s sin estáticas en el
  corredor. Sin persona fresca no hay override; sin hueco: STOP (la FSM sigue en FOLLOW).
- **APPROACH**: igual con el corredor hacia la esquina; el cmd de VFH reemplaza al de la maniobra (no en la espera de 5 s).
- **GUIDE**: go-to-goal con VFH a <= 0.15 m/s hasta la esquina de inicio (`esquinas.inicio`; si el PC no la avisó, la
  pose del primer odom). Persona detrás, distancia d: < 1.0 m normal; 1.0-1.3 m `LIMIT` 0.06 m/s; > 1.3 m o persona
  no fresca (> 0.5 s) -> STOP hasta d < 1.0 m. A < 0.3 m de la meta: `INICIO_ALCANZADO` -> DONE ("Llegamos. Fin del
  recorrido"). El bloqueo dinámico aplica en GUIDE y vuelve sin repetir "Sígueme". PERSONA_PERDIDA & co. se ignoran en
  GUIDE: la parada por distancia o pérdida la maneja navegación.
- Una celda nueva junto a una ESTATICA se clasifica ESTATICA: sin esto el borde de una columna, que se descubre al
  moverse, disparaba falsos `OBSTACULO_DINAMICO` ("Permiso") ante cualquier objeto estático.

Pendiente: el barrido virtual de la D415 (el LiDAR no ve las tabletas de 10 cm: la profundidad es obligatoria) y la
vigilancia de la persona en GUIDE desde el PC (la C270 solo se procesa en WAIT_PERSON: `pc/seguir.py:41`).

## 10. Calibración (después del paso 1)

Se hace desde cero y **sobre la imagen transmitida** (gris + JPEG), porque la compresión cambia
el margen y el alcance de detección. Script `calibrar.py` en el PC, que genera `calibracion.yaml`:

1. Intrínsecos de la C270 con tablero de ajedrez. Los de la D415 vienen de la SDK (en `HELLO`).
2. Pose de cada cámara respecto al robot (hoy marcada MEASURE en `social_nav.yaml:64-74`).
3. Por cada ID del diccionario, a 0.5, 1.0, 1.5 y 2.0 m: error de distancia, `decision_margin`
   y tasa de detección. De ahí salen el umbral de margen y la distancia máxima confiable por tag.
4. `corner_tag_inset` de cada esquina.

## 11. Orden de trabajo

1. `cam_streamer` en C++, receptor en el PC y grabación (`--grabar`). Launch nuevo sin drivers ROS de cámaras.
2. Calibración de cámaras y tags (§10).
3. `robot_core`: estado global, FSM y árbitro.
4. Seguimiento en el PC (FOLLOW, LOST, esquinas, vigilancia en la fase 2).
5. Integración del módulo de navegación (§9).
6. Matriz de escenarios (§12), offline y en el robot.

### Estado del trabajo (2026-11-30)

| Paso | Estado |
|---|---|
| 1. `cam_streamer`, receptor, `--grabar` | Hecho. |
| 2. Calibración | Tags medidos (±3 cm en el de persona). **Falta medir la pose de la D415** (`pc/seguimiento.yaml`) y la C270. |
| 3. `robot_core` | Hecho: estado, FSM (FOLLOW, LOST, maniobra de la esquina, bloqueo dinámico, GUIDE, DONE y congelado; solo APPROACH_BLOCKED es stub), árbitro, control TCP, voz, ROS, `CAM_SELECT`. |
| 4. Seguimiento en el PC | FOLLOW, LOST, esquinas y persona detrás, con `--ver`, `--grabar` y `--reproducir`. **Falta** la vigilancia durante GUIDE. |
| 5. Navegación | Maniobra de la esquina, grilla y bloqueo dinámico, evasión VFH (FOLLOW, APPROACH) y GUIDE (§9), probados en simulación cinemática (`tests/test_core_integracion.py`; tick de ~0.5-1.6 ms en el PC con 450 rayos). **Falta el barrido virtual de la D415, la persona en GUIDE desde el PC y probar todo en el robot.** |
| 6. Matriz de escenarios | 1 a 6 con datos sintéticos; **falta en el robot**. |

Verificado sin robot (`cd software && pc/.venv/bin/python -m pytest`): FSM, árbitro, enlace,
seguimiento con datos sintéticos y lazo completo por TCP con cámara dibujada.

Verificado en la Pi con `--dry-run`, robot en el suelo y sin persona: STATE a 20 Hz, 25 fps,
captura→`CMD` mediana 29 ms (p95 40 ms), cmd `(0, 0)`, `cmd_vel` sin publicadores,
`robot_core` ~22 % de un núcleo. **No** se ha probado con las ruedas ni con el tag real.

Avisos abiertos:

1. **Alimentación del altavoz.** La única vez que sonó una frase en la Pi ("Sin conexión",
   18:54:52.895), 45 ms después el kernel marcó sobrecorriente USB: se cayeron D415, motores y LiDAR
   y `wallens` se reinició solo. La misma desconexión sin audio no produjo nada. Es un solo
   evento: revisar de dónde se alimenta el altavoz antes de usar la voz (probable: un puerto USB de
   la Pi, que comparte 1.2 A entre todo). Mientras tanto, `v2.sh start --sin-voz`.
   Sebastián reporta la voz resuelta (2026-11-30, 19:05). Si vuelve a caer el USB, usar `--sin-voz`.
2. Tras esa caída USB, en el minuto siguiente `cam_streamer` reabrió la C270 pero no hubo señal de
   que recuperara la D415. Reiniciar con `v2.sh start`.
3. El driver instalado en la Pi tiene `max_linear: 0.21`, no 0.19 (§2). `robot_core` y el PC saturan a 0.19.
4. El tag de persona (7.55 cm) se detecta hasta ~2.2 m.

Primera prueba en el robot (`grabaciones/e1_1130_190609`): siguió bien; al perder a la persona buscó
por el lado contrario porque la estimación saltaba entre los tags de las dos piernas (73 cambios en
37 s). Corregido con la fusión de piernas y la búsqueda dirigida (§8): repitiendo la grabación elige
el lado correcto y el ruido de posición baja de 8.7 a 2.2 cm (p95). Probado después en el robot
(`e4_1130_191911`): Sebastián da el seguimiento por validado.

Voz al máximo: `v2.sh start` pone el altavoz al 100 % y `robot_core.voz` sube las frases flojas a todo
el rango (originales en `~/.config/social_nav/voice/originales/`). Más volumen es más consumo (aviso 1).

## 12. Matriz de validación

Cada escenario se prueba offline (grabación repetida en el PC) y en el robot.

1. Persona en línea recta a 0.5 m/s.
2. Persona que gira 90°.
3. Oclusión corta (menos de 1.5 s) por otra persona.
4. Oclusión larga (más de 1.5 s): búsqueda y voz.
5. Persona demasiado rápida (más de 1.2 m): voz "Más despacio".
6. Corte de WiFi de 1 s y de 5 s.
7. Tag de la esquina lejana visible lejos y a menos de 1.8 m.
8. Otra persona sin tag cruzando.

## 13. Fuera de alcance

- Redes neuronales: quedan como trabajo futuro para la presentación.
- Subir el límite de 0.19 m/s del driver.
- Señal visual con hardware: la señal de esquina es por voz.

## 14. Servicios en la Pi

| Servicio | Decisión |
|---|---|
| `wallens.service` (driver, IMU, batería, LiDAR, EKF, `freno_lidar`, TF fijas) | Se usa siempre. Fijado a los núcleos 0 y 1. |
| `social-nav.service` (launch v1 con drivers ROS de cámaras) | Se reemplaza por `social-nav-v2` (`cam_streamer` + `robot_core`). Se conserva como respaldo. |
| `social-nav-v2.target` (`cam-streamer`, `robot-core`) | Servicios **de usuario** (`software/systemd/user`, sin root), núcleos 2 y 3. Nunca arrancan solos: `software/scripts/v2.sh start\|stop`. |
| `wallens-mision.service` (misión de frutas) | No se usa. |
| `cam_streamer` | Núcleos 2 y 3 (`taskset -c 2,3`). |

Servicios de Ubuntu que se apagan con `software/scripts/pi-servicios.sh`
(y se revierten con `pi-servicios.sh revertir`):
- Actualizaciones automáticas (`unattended-upgrades`, `apt-daily*`, `fwupd-refresh`, `update-notifier*`, `motd-news`, `man-db`).
- Servicios sin uso: snapd, open-vm-tools, multipath, iSCSI, LVM, udisks2, apport, pollinate,
  ubuntu-advantage y lttng.
- ModemManager se enmascara porque sondea los seriales USB del robot.

`cloud-init` ya estaba desactivado. `ufw` está instalado con el firewall apagado.

### Medición de `cam_streamer` en la Pi (2026-11-30)

- D415 a 25 fps: **~24.5 fps** recibidos en el PC, JPEG medio de **~23.5 KB**, ~18 % de un núcleo y 30 MB de RAM.
- C270: **~24.8 fps** con JPEG de ~12 KB.
- `CAM_SELECT` funciona. La máscara define qué cámaras se envían: para GUIDE hay que usar `mask=3` (D415 a 3 fps, C270 a 25 fps).
