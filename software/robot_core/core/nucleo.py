"""Núcleo del robot: une enlace, navegación, FSM y árbitro en un tick determinista (sin E/S).

Orden de un tick:
  vigilancia del enlace -> Navegacion.tick -> FSM (todos los eventos del tick) -> árbitro -> snapshot.
El tiempo entra siempre como argumento (CLOCK_MONOTONIC en ns), así que se prueba sin robot.
"""
from __future__ import annotations

import logging
import math
from collections import deque
from dataclasses import dataclass, replace

from . import arbitro
from .estado import (AUTORIDAD, CmdFinal, Esquinas, EstadoGlobal, Persona, Pose, Salud, Seguridad)
from .eventos import DE_SEGUIMIENTO, Evento, Tipo
from .fsm import FSM
from .navegacion import Barrido, Navegacion, Profundidad, SalidaNavegacion, crear_navegacion

T_ENLACE_CAIDO_NS = 2_000_000_000   # sin CMD -> "Sin conexión" y FSM congelada (§7)
EDAD_MAX_CMD_NS = 500_000_000       # un CMD con un cuadro más viejo que esto no sirve (atascos de red)
EDAD_MAX_EVENTO_NS = 1_000_000_000
EDAD_MIN_NS = -50_000_000           # sello "del futuro": relojes distintos
HISTORIAL_ODOM_NS = 1_200_000_000   # historial que se envía al PC (~1 s)

log = logging.getLogger("robot_core")


@dataclass(frozen=True)
class CmdSeguimiento:
    vx: float
    w: float
    t_captura_ns: int
    persona: Persona | None = None


@dataclass(frozen=True)
class SalidaTick:
    estado: EstadoGlobal
    voces: list


class Nucleo:
    def __init__(self, navegacion: Navegacion | None = None, fsm: FSM | None = None):
        self.navegacion = navegacion or crear_navegacion()
        self.fsm = fsm or FSM()
        self.estado = EstadoGlobal()
        self._odom: deque[Pose] = deque()
        self._scan: Barrido | None = None
        self._prof: Profundidad | None = None
        self._orden: arbitro.Orden | None = None
        self._latencia_ms: float | None = None
        self._persona: tuple[Persona, int] | None = None
        self._esquinas = Esquinas()
        self._eventos: list[Evento] = []
        self._caido = False
        self._nav: SalidaNavegacion | None = None
        self._t_nav: int | None = None
        self._t_tick: int | None = None
        self._error_nav = False
        self.descartados = 0          # CMD / EVENT demasiado viejos (diagnóstico)

    # ------------------------------------------------------------------ entradas
    def recibir_odom(self, pose: Pose) -> None:
        if self._odom and pose.t_ns <= self._odom[-1].t_ns:
            return
        self._odom.append(pose)
        while pose.t_ns - self._odom[0].t_ns > HISTORIAL_ODOM_NS:
            self._odom.popleft()

    def historial_odom(self) -> list[Pose]:
        return list(self._odom)

    @property
    def ultimo_scan(self) -> Barrido | None:
        return self._scan

    def recibir_scan(self, scan: Barrido) -> None:
        self._scan = scan

    def recibir_profundidad(self, prof: Profundidad) -> None:
        self._prof = prof

    def recibir_cmd(self, cmd: CmdSeguimiento, t_rx_ns: int) -> bool:
        """False si se descarta por viejo: no mueve el robot ni cuenta como enlace vivo."""
        edad = t_rx_ns - cmd.t_captura_ns
        if not EDAD_MIN_NS <= edad <= EDAD_MAX_CMD_NS:
            self.descartados += 1
            return False
        self._orden = arbitro.Orden(cmd.vx, cmd.w, t_rx_ns)
        self._latencia_ms = edad / 1e6
        if cmd.persona is not None:
            self._persona = (cmd.persona, t_rx_ns)
        if self._caido:
            self._caido = False
            self._eventos.append(Evento(Tipo.ENLACE_OK))
        return True

    def recibir_evento(self, evento: Evento, t_captura_ns: int, t_rx_ns: int) -> bool:
        """Evento del PC. Solo se aceptan los de seguimiento y recientes."""
        if evento.tipo not in DE_SEGUIMIENTO or not EDAD_MIN_NS <= t_rx_ns - t_captura_ns <= EDAD_MAX_EVENTO_NS:
            self.descartados += 1
            return False
        self._eventos.append(evento)
        return True

    # ------------------------------------------------------------------ tick
    def tick(self, t_ns: int) -> SalidaTick:
        dt = 0.0 if self._t_tick is None else min(max((t_ns - self._t_tick) / 1e9, 0.0), 0.2)
        self._t_tick = t_ns
        eventos, self._eventos = self._eventos, []
        eventos = [e for e in eventos if self.navegacion.acepta(e, self.estado)]
        t_cmd = self._orden.t_ns if self._orden else None     # llegada del último CMD válido
        if not self._caido and t_cmd is not None and t_ns - t_cmd >= T_ENLACE_CAIDO_NS:
            self._caido = True
            eventos.append(Evento(Tipo.ENLACE_CAIDO))

        odom = self._odom[-1] if self._odom else None
        previo = replace(self.estado, t_ns=t_ns, persona=self._persona_en(t_ns), odom=odom)
        try:
            salida = self.navegacion.tick(self._scan, self._prof, odom, previo)
            self._nav, self._t_nav = salida, t_ns
            eventos.extend(salida.eventos)
            self._error_nav = False
        except Exception:      # un fallo de navegación detiene el robot, no el proceso
            if not self._error_nav:
                log.exception("Navegacion.tick fallo: el robot se detiene")
            self._error_nav = True

        for e in eventos:
            self._anotar_esquina(e)
        voces = self.fsm.paso(dt, eventos)
        autoridad = AUTORIDAD[self.fsm.estado]
        t_odom = odom.t_ns if odom else None
        d = arbitro.arbitrar(t_ns, autoridad, self._orden, self._nav, self._t_nav, t_cmd, t_odom)

        def edad(t: int | None) -> float | None:
            return None if t is None else (t_ns - t) / 1e9

        self.estado = EstadoGlobal(
            t_ns=t_ns,
            fsm=self.fsm.info(),
            autoridad=autoridad,
            persona=previo.persona,
            esquinas=replace(self._esquinas, fase=self.fsm.estado.fase),
            seguridad=Seguridad(d.modo, d.v_max, d.motivo),
            salud=Salud(edad(t_cmd), edad(t_odom),
                        edad(self._scan.t_ns if self._scan else None),
                        edad(self._prof.t_ns if self._prof else None),
                        edad(self._t_nav), self._latencia_ms, self._caido),
            cmd_final=CmdFinal(d.vx, d.w, d.origen),
            odom=odom,
        )
        return SalidaTick(self.estado, voces)

    # ------------------------------------------------------------------
    def _persona_en(self, t_ns: int) -> Persona | None:
        if self._persona is None:
            return None
        p, t_rx = self._persona
        extra = max(t_ns - t_rx, 0) / 1e9
        return replace(p, edad=p.edad + extra, predicha=p.predicha or extra > 0.3)

    def _anotar_esquina(self, e: Evento) -> None:
        if e.tipo not in (Tipo.ESQUINA_VISTA, Tipo.ESQUINA_LIDAR):
            return
        rol = e.datos.get("rol", "esquina_lejana")
        try:
            xy = (float(e.datos["x"]), float(e.datos["y"]))
        except (KeyError, TypeError, ValueError):
            xy = None
        if xy is not None and not all(map(math.isfinite, xy)):
            xy = None
        if xy is not None:
            self._esquinas = replace(self._esquinas, ultima="esquina_inicio" if rol == "esquina_inicio"
                                     else "esquina_lejana")
        if rol == "esquina_inicio":
            self._esquinas = replace(self._esquinas, inicio=xy or self._esquinas.inicio, inicio_vista=True)
        else:
            self._esquinas = replace(self._esquinas, lejana=xy or self._esquinas.lejana, lejana_vista=True)
