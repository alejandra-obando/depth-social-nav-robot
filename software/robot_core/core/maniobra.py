"""Maniobra de la esquina, fin de la fase 1 (docs/arquitectura_v2.md §9). Python puro.

  APPROACH     espera a que la persona se quite y va (go-to-goal en polares, Aicardi et al. 1995) hasta
               `distancia` del tag de la esquina -> ESQUINA_ALCANZADA.
  TURN_AROUND  gira 180° y avanza `avance`, medido con odometría -> VUELTA_COMPLETA.
  Resto        PASS; en SIGNAL y WAIT_PERSON el robot queda quieto (GUIDE: core/navegacion_social.py).

No esquiva obstáculos: solo lo protege freno_lidar (si algo se atraviesa, el robot espera).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .estado import Estado, EstadoGlobal, Pose
from .eventos import Evento, Tipo
from .navegacion import Navegacion, SalidaNavegacion


@dataclass(frozen=True)
class ParamsManiobra:
    t_apartarse: float = 5.0      # [s] quieto mientras suena "Hazte a un lado" y la persona se quita
    distancia: float = 0.5        # [m] de base_link (centro del eje de las ruedas) al tag
    tolerancia: float = 0.02      # [m]
    tolerancia_rumbo: float = 0.15  # [rad] al llegar queda mirando el tag
    v_max: float = 0.12           # [m/s]
    v_min: float = 0.04
    w_max: float = 0.5            # [rad/s]
    w_min: float = 0.2            # por debajo el robot puede no moverse
    kp_v: float = 0.5             # [1/s]
    kp_w: float = 1.4
    avance: float = 0.5           # [m] después de girar
    tolerancia_giro: float = 0.035  # [rad]


def _envolver(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _limitar(v: float, m: float) -> float:
    return max(-m, min(m, v))


class NavegacionEsquina(Navegacion):
    def __init__(self, params: ParamsManiobra = ParamsManiobra()):
        self.p = params
        self._estado: Estado | None = None
        self._reiniciar()

    def _reiniciar(self) -> None:
        self._rol: str | None = None        # esquina fijada al entrar en APPROACH
        self._llego = False
        self._espero = False                # ya se cumplió la espera `t_apartarse`
        self._giro = 0.0                    # [rad] girado en TURN_AROUND
        self._yaw: float | None = None
        self._inicio: tuple[float, float, float] | None = None   # pose al terminar de girar

    def tick(self, scan, obstaculos_profundidad, odom: Pose | None, estado: EstadoGlobal) -> SalidaNavegacion:
        nombre = estado.fsm.estado
        # BLOQUEADO_DINAMICO es transparente: al volver no se reinicia la maniobra (ni se repite la espera).
        efectivo = estado.fsm.previo if nombre == Estado.BLOQUEADO_DINAMICO and estado.fsm.previo else nombre
        if efectivo != self._estado:
            self._estado = efectivo
            self._reiniciar()
        if nombre not in (Estado.APPROACH, Estado.TURN_AROUND):
            return SalidaNavegacion(cmd=(0.0, 0.0))
        if odom is None or estado.fsm.congelado:
            return SalidaNavegacion(cmd=(0.0, 0.0))
        return self._aproximar(odom, estado) if nombre == Estado.APPROACH else self._vuelta(odom)

    def _meta(self, estado: EstadoGlobal) -> tuple[float, float] | None:
        """Tag de la esquina a la que va APPROACH (se fija al entrar)."""
        self._rol = self._rol or estado.esquinas.ultima
        return estado.esquinas.inicio if self._rol == "esquina_inicio" else estado.esquinas.lejana

    def _aproximar(self, odom: Pose, estado: EstadoGlobal) -> SalidaNavegacion:
        p = self.p
        llegada = SalidaNavegacion(cmd=(0.0, 0.0), eventos=[Evento(Tipo.ESQUINA_ALCANZADA)])
        if self._llego:
            return llegada
        meta = self._meta(estado)
        if meta is None:
            return SalidaNavegacion(cmd=(0.0, 0.0))
        dx, dy = meta[0] - odom.x, meta[1] - odom.y
        restante = math.hypot(dx, dy) - p.distancia
        rumbo = _envolver(math.atan2(dy, dx) - odom.yaw)
        cerca = restante <= p.tolerancia
        if cerca and abs(rumbo) <= p.tolerancia_rumbo:
            self._llego = True
            return llegada
        self._espero = self._espero or estado.fsm.t_en_estado >= p.t_apartarse
        if not self._espero:
            return SalidaNavegacion(cmd=(0.0, 0.0))
        w = _limitar(p.kp_w * rumbo, p.w_max)
        if cerca:                            # ya está a la distancia: solo falta mirarlo
            return SalidaNavegacion(cmd=(0.0, math.copysign(max(abs(w), p.w_min), w)))
        v = 0.0
        if abs(rumbo) < 0.6:                 # primero girar, luego avanzar
            v = max(min(p.kp_v * restante, p.v_max) * math.cos(rumbo) ** 2, p.v_min)
        return SalidaNavegacion(cmd=(v, w))

    def _vuelta(self, odom: Pose) -> SalidaNavegacion:
        p = self.p
        if self._yaw is not None:
            self._giro += _envolver(odom.yaw - self._yaw)
        self._yaw = odom.yaw
        if self._inicio is None:
            falta = math.pi - self._giro     # siempre hacia la izquierda
            if abs(falta) > p.tolerancia_giro:
                w = math.copysign(min(max(abs(p.kp_w * falta), p.w_min), p.w_max), falta)
                return SalidaNavegacion(cmd=(0.0, w))
            self._inicio = (odom.x, odom.y, odom.yaw)
        x, y, rumbo = self._inicio
        falta = p.avance - ((odom.x - x) * math.cos(rumbo) + (odom.y - y) * math.sin(rumbo))
        if falta <= p.tolerancia:
            return SalidaNavegacion(cmd=(0.0, 0.0), eventos=[Evento(Tipo.VUELTA_COMPLETA)])
        v = max(min(p.kp_v * falta, p.v_max), p.v_min)
        return SalidaNavegacion(cmd=(v, _limitar(p.kp_w * _envolver(rumbo - odom.yaw), p.w_max)))
