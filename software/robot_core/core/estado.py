"""Estado global del robot (docs/arquitectura_v2.md §5): dataclasses inmutables.

Cada tick del núcleo produce un snapshot nuevo (`EstadoGlobal`), que se loguea y se envía al PC.
Todos los sellos de tiempo son CLOCK_MONOTONIC de la Pi en nanosegundos (el reloj de cam_streamer).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class Estado(str, Enum):
    FOLLOW = "FOLLOW"
    LOST = "LOST"
    APPROACH = "APPROACH"
    APPROACH_BLOCKED = "APPROACH_BLOCKED"
    SIGNAL = "SIGNAL"
    TURN_AROUND = "TURN_AROUND"
    GUIDE = "GUIDE"
    WAIT_PERSON = "WAIT_PERSON"
    DONE = "DONE"
    BLOQUEADO_DINAMICO = "BLOQUEADO_DINAMICO"

    @property
    def fase(self) -> int:
        """Fase del parcial. BLOQUEADO_DINAMICO es de la fase 1 mientras no exista la fase 2."""
        return 2 if self in (Estado.TURN_AROUND, Estado.GUIDE, Estado.WAIT_PERSON, Estado.DONE) else 1


class Autoridad(str, Enum):
    SEGUIMIENTO = "SEGUIMIENTO"
    NAVEGACION = "NAVEGACION"
    FSM = "FSM"  # el robot quieto (SIGNAL) o nadie (DONE)


class Modo(str, Enum):
    """Modo de seguridad que pide navegación (capa 1 del árbitro, §7)."""
    PASS = "PASS"
    LIMIT = "LIMIT"
    STOP = "STOP"
    OVERRIDE = "OVERRIDE"


# Autoridad de movimiento por estado (§6).
AUTORIDAD = {
    Estado.FOLLOW: Autoridad.SEGUIMIENTO,
    Estado.LOST: Autoridad.SEGUIMIENTO,
    Estado.SIGNAL: Autoridad.FSM,
    Estado.APPROACH: Autoridad.NAVEGACION,
    Estado.APPROACH_BLOCKED: Autoridad.NAVEGACION,
    Estado.TURN_AROUND: Autoridad.NAVEGACION,
    Estado.GUIDE: Autoridad.NAVEGACION,
    Estado.WAIT_PERSON: Autoridad.NAVEGACION,
    Estado.BLOQUEADO_DINAMICO: Autoridad.NAVEGACION,
    Estado.DONE: Autoridad.FSM,
}


@dataclass(frozen=True)
class Pose:
    """Pose del robot en el marco `odom`."""
    t_ns: int
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Persona:
    """Estimación de la persona que calcula el PC, en el marco `odom`."""
    x: float
    y: float
    vx: float
    vy: float
    edad: float          # [s] desde la última vez que se vio el tag
    rol: str             # rol del tag visto (persona_espalda, persona_pecho)
    predicha: bool       # True si el último cuadro no la vio (posición extrapolada)


@dataclass(frozen=True)
class Esquinas:
    inicio: tuple[float, float] | None = None   # (x, y) en odom
    lejana: tuple[float, float] | None = None
    inicio_vista: bool = False
    lejana_vista: bool = False
    ultima: str | None = None                   # rol de la última esquina avisada
    fase: int = 1


@dataclass(frozen=True)
class InfoFsm:
    estado: Estado = Estado.FOLLOW
    previo: Estado | None = None
    t_en_estado: float = 0.0    # [s]; no avanza con el enlace caído
    congelado: bool = False


@dataclass(frozen=True)
class Seguridad:
    modo: Modo = Modo.PASS
    v_max: float | None = None
    motivo: str = ""


@dataclass(frozen=True)
class Salud:
    """Edades [s] del último mensaje de cada fuente (None = nunca llegó)."""
    edad_cmd: float | None = None
    edad_odom: float | None = None
    edad_scan: float | None = None
    edad_profundidad: float | None = None
    edad_navegacion: float | None = None
    latencia_ms: float | None = None   # captura del cuadro -> llegada de su CMD
    enlace_caido: bool = False


@dataclass(frozen=True)
class CmdFinal:
    vx: float = 0.0
    w: float = 0.0
    origen: str = "inicio"


@dataclass(frozen=True)
class EstadoGlobal:
    t_ns: int = 0
    fsm: InfoFsm = field(default_factory=InfoFsm)
    autoridad: Autoridad = Autoridad.SEGUIMIENTO
    persona: Persona | None = None
    esquinas: Esquinas = field(default_factory=Esquinas)
    seguridad: Seguridad = field(default_factory=Seguridad)
    salud: Salud = field(default_factory=Salud)
    cmd_final: CmdFinal = field(default_factory=CmdFinal)
    odom: Pose | None = None
