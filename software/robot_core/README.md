# robot_core

Proceso del robot (Python, `docs/arquitectura_v2.md` §3 a §7): estado global, FSM, árbitro, voz y el
canal de control con el PC. `core/` es Python puro, sin ROS.

| Archivo | Qué hace |
|---|---|
| `core/estado.py`, `core/eventos.py` | `EstadoGlobal`, estados, autoridad, eventos |
| `core/fsm.py` | tabla de reglas y temporizadores; cámara por estado |
| `core/arbitro.py` | dos capas, timeouts de 300 ms, límites 0.19 m/s y 1 rad/s |
| `core/navegacion.py` | **interfaz que implementa navegación** (hoy `NavegacionEsquina`) |
| `core/maniobra.py` | llegar a la esquina, darse la vuelta, esperar a la persona y volver por la misma ruta (sin evasión) |
| `core/nucleo.py` | un tick: enlace, navegación, FSM, árbitro |
| `servidor.py`, `protocolo.py` | TCP 5601 (gemelo de `pc/protocolo.py`) |
| `voz.py`, `camaras.py` | nombres de las frases (suenan en el PC, nunca en el robot); `CAM_SELECT` y profundidad por el socket de `cam_streamer` |
| `adaptador_ros.py`, `adaptador_sim.py` | ROS (`odometry/filtered`, `scan`, `cmd_vel`) o robot simulado |

```bash
cd software && pc/.venv/bin/python -m pytest                     # pruebas (sin robot)
cd software && pc/.venv/bin/python -m robot_core --sin-ros             # robot simulado en el PC
```

En la Pi lo arranca el servicio de usuario `robot-core` (`software/scripts/v2.sh start`).

## Para navegación

Cambien lo que devuelve `crear_navegacion()` en `core/navegacion.py`. Las transiciones de los estados
que hoy son stubs se añaden en las tablas `REGLAS` y `TEMPORIZADORES` de `core/fsm.py`.
