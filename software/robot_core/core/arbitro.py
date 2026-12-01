"""Árbitro de dos capas (docs/arquitectura_v2.md §7). Función pura: sin estado propio.

  1. Seguridad (siempre): el modo de navegación (PASS / LIMIT / STOP / OVERRIDE).
  2. Misión: el estado de la FSM decide qué fuente tiene la autoridad.
Cada fuente vence a los 300 ms. Por encima de todo: sin CMD reciente del PC (enlace) o sin
odometría reciente, el robot se detiene. La salida se satura a los límites del robot.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .estado import Autoridad, Modo
from .navegacion import SalidaNavegacion

TIMEOUT_NS = 300_000_000      # fuentes de comando
TIMEOUT_ODOM_NS = 500_000_000
MARGEN_RELOJ_NS = 100_000_000
V_MAX = 0.19                  # [m/s]
W_MAX = 1.0                   # [rad/s]


@dataclass(frozen=True)
class Orden:
    vx: float
    w: float
    t_ns: int                 # llegada al robot


@dataclass(frozen=True)
class Decision:
    vx: float
    w: float
    origen: str
    modo: Modo
    v_max: float | None
    motivo: str


def _fresca(t_ahora: int, t_ns: int | None, limite: int = TIMEOUT_NS) -> bool:
    # El hilo de red puede sellar un mensaje justo después de que el tick tomó la hora: margen negativo.
    return t_ns is not None and -MARGEN_RELOJ_NS <= t_ahora - t_ns <= limite


def _limitar(v: float, m: float) -> float:
    return float(max(-m, min(m, v))) if math.isfinite(v) else 0.0


def arbitrar(t_ns: int, autoridad: Autoridad, seguimiento: Orden | None,
             navegacion: SalidaNavegacion | None, t_navegacion_ns: int | None,
             t_cmd_ns: int | None, t_odom_ns: int | None) -> Decision:
    """`t_cmd_ns`: llegada del último CMD válido (vida del enlace)."""
    nav_viva = navegacion is not None and _fresca(t_ns, t_navegacion_ns)
    modo = navegacion.modo if nav_viva else Modo.STOP
    v_max = navegacion.v_max if nav_viva else None
    v_max = float(v_max) if v_max is not None and math.isfinite(v_max) else None

    def parar(origen: str, motivo: str) -> Decision:
        return Decision(0.0, 0.0, origen, modo, v_max, motivo)

    if not _fresca(t_ns, t_cmd_ns):
        return parar("enlace", "sin CMD del PC en 300 ms")
    if not _fresca(t_ns, t_odom_ns, TIMEOUT_ODOM_NS):
        return parar("sin_odom", "sin odometria reciente")
    if not nav_viva:
        return parar("navegacion_muda", "navegacion no habla")

    # Capa 2: la fuente con autoridad.
    cmd, origen, motivo = (0.0, 0.0), autoridad.value, ""
    if autoridad == Autoridad.SEGUIMIENTO:
        if seguimiento is not None and _fresca(t_ns, seguimiento.t_ns):
            cmd = (seguimiento.vx, seguimiento.w)
        else:
            motivo = "seguimiento no habla"
    elif autoridad == Autoridad.NAVEGACION:
        if navegacion.cmd is not None:
            cmd = navegacion.cmd
        else:
            motivo = "navegacion sin comando"

    # Capa 1: seguridad.
    if modo == Modo.STOP:
        cmd, origen, motivo = (0.0, 0.0), "STOP", "navegacion pide STOP"
    elif modo == Modo.OVERRIDE:
        if navegacion.cmd is None:
            cmd, origen, motivo = (0.0, 0.0), "STOP", "OVERRIDE sin cmd"
        else:
            cmd, origen, motivo = navegacion.cmd, "OVERRIDE", ""
    elif modo == Modo.LIMIT:
        if v_max is None:
            cmd, motivo = (0.0, cmd[1]), "LIMIT sin v_max"
        else:
            cmd, motivo = (min(cmd[0], max(v_max, 0.0)), cmd[1]), motivo or "LIMIT"

    return Decision(_limitar(cmd[0], V_MAX), _limitar(cmd[1], W_MAX), origen, modo, v_max, motivo)
