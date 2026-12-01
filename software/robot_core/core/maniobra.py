"""Maniobra de la esquina y regreso al inicio (docs/arquitectura_v2.md §9). Python puro.

  APPROACH     espera a que la persona se quite y va (go-to-goal en polares, Aicardi et al. 1995) hasta
               `distancia` del tag de la esquina -> ESQUINA_ALCANZADA.
  TURN_AROUND  gira 180° y avanza `avance`, medido con odometría -> VUELTA_COMPLETA.
  GUIDE        recorre al revés la ruta de la fase 1 hasta donde arrancó -> INICIO_ALCANZADO. A menos
               de `radio_ajuste` del inicio busca el tag de llegada: si lo ve, termina a `distancia`
               de él (como en APPROACH); si no, termina donde arrancó, solo con odometría.
  Resto        PASS; en SIGNAL y WAIT_PERSON el robot queda quieto.

Un tag de esquina a menos de `radio_inicio` de donde arrancó es el de llegada: no termina la fase 1.

La ruta es la odometría guardada desde que se vio a la persona por primera vez (el robot aún no se
había movido) hasta la esquina, sin los bucles.

No esquiva obstáculos: solo lo protege freno_lidar (si algo se atraviesa, el robot espera). Volver
por donde ya pasó evita los obstáculos fijos, incluidos los bajos que el LiDAR no ve.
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
    # Regreso (GUIDE)
    paso_ruta: float = 0.2        # [m] entre puntos guardados
    cierre_bucle: float = 0.25    # [m] pasar tan cerca de un punto anterior borra el rodeo
    mira: float = 0.35            # [m] persigue el primer punto de la ruta más lejano que esto
    v_guia: float = 0.15          # [m/s]
    tolerancia_inicio: float = 0.15  # [m]
    radio_ajuste: float = 1.0     # [m] del inicio: desde aquí se busca el tag de llegada
    radio_inicio: float = 2.0     # [m] del inicio: un tag de esquina más cerca es el de llegada


def _envolver(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _limitar(v: float, m: float) -> float:
    return max(-m, min(m, v))


class NavegacionEsquina(Navegacion):
    def __init__(self, params: ParamsManiobra = ParamsManiobra()):
        self.p = params
        self._estado: Estado | None = None
        self.ruta: list[tuple[float, float]] = []    # [0] es donde arrancó
        self._i: int | None = None                   # punto de la ruta que se persigue
        self._mira: tuple[float, float] | None = None  # ese punto, en odom (None si no se persigue ruta)
        self._llegada: tuple[float, float] | None = None   # tag de llegada visto en el regreso
        self._reiniciar()

    def _reiniciar(self) -> None:
        self._rol: str | None = None        # esquina fijada al entrar en APPROACH
        self._llego = False
        self._espero = False                # ya se cumplió la espera `t_apartarse`
        self._giro = 0.0                    # [rad] girado en TURN_AROUND
        self._yaw: float | None = None
        self._inicio: tuple[float, float, float] | None = None   # pose al terminar de girar

    def acepta(self, evento: Evento, estado: EstadoGlobal) -> bool:
        if (evento.tipo != Tipo.ESQUINA_VISTA or not self.ruta
                or estado.fsm.estado not in (Estado.FOLLOW, Estado.LOST)):
            return True
        try:
            xy = (float(evento.datos["x"]), float(evento.datos["y"]))
        except (KeyError, TypeError, ValueError):
            return True
        return math.dist(xy, self.ruta[0]) >= self.p.radio_inicio

    def tick(self, scan, obstaculos_profundidad, odom: Pose | None, estado: EstadoGlobal) -> SalidaNavegacion:
        nombre = estado.fsm.estado
        # BLOQUEADO_DINAMICO es transparente: al volver no se reinicia la maniobra (ni se repite la espera).
        efectivo = estado.fsm.previo if nombre == Estado.BLOQUEADO_DINAMICO and estado.fsm.previo else nombre
        if efectivo != self._estado:
            self._estado = efectivo
            self._reiniciar()
        fase1 = nombre in (Estado.FOLLOW, Estado.LOST, Estado.APPROACH)
        if fase1 and odom is not None and estado.persona is not None:
            self._recordar(odom)
        if efectivo != Estado.GUIDE:
            self.afinando = False
        quieto = SalidaNavegacion(cmd=(0.0, 0.0))
        if odom is None or estado.fsm.congelado:
            return quieto
        if nombre == Estado.APPROACH:
            return self._aproximar(odom, estado)
        if nombre == Estado.TURN_AROUND:
            return self._vuelta(odom)
        if nombre == Estado.GUIDE:
            return self._guiar(odom, estado)
        return quieto

    def _recordar(self, odom: Pose) -> None:
        q = (odom.x, odom.y)
        self._i = None
        if self.ruta and math.dist(q, self.ruta[-1]) < self.p.paso_ruta:
            return
        for k in range(len(self.ruta) - 3):          # los 3 últimos siempre están cerca
            if math.dist(q, self.ruta[k]) < self.p.cierre_bucle:
                del self.ruta[k + 1:]
                return
        self.ruta.append(q)

    def _guiar(self, odom: Pose, estado: EstadoGlobal) -> SalidaNavegacion:
        p = self.p
        llegada = SalidaNavegacion(cmd=(0.0, 0.0), eventos=[Evento(Tipo.INICIO_ALCANZADO)])
        self._mira = None
        if self._llego:
            return llegada
        if not self.ruta:
            return SalidaNavegacion(cmd=(0.0, 0.0))
        aqui = (odom.x, odom.y)
        self.afinando = self._llegada is not None or math.dist(aqui, self.ruta[0]) <= p.radio_ajuste
        if self.afinando:
            e = estado.esquinas
            tag = e.inicio if e.ultima == "esquina_inicio" else e.lejana
            # Las posiciones guardadas de la fase 1 quedan lejos del inicio: no pasan este filtro.
            if tag is not None and math.dist(tag, self.ruta[0]) < p.radio_inicio:
                self._llegada = tag
        if self._llegada is not None:
            cmd = self._hacia_tag(odom, self._llegada)
            if cmd is None:
                self._llego = True
                return llegada
            return SalidaNavegacion(cmd=cmd)
        if self._i is None:
            self._i = min(range(len(self.ruta)), key=lambda k: math.dist(aqui, self.ruta[k]))
        while self._i > 0 and math.dist(aqui, self.ruta[self._i]) < p.mira:
            self._i -= 1
        x, y = self.ruta[self._i]
        self._mira = (x, y)
        d = math.hypot(x - odom.x, y - odom.y)
        if self._i == 0 and d <= p.tolerancia_inicio:
            self._llego = True
            return llegada
        rumbo = _envolver(math.atan2(y - odom.y, x - odom.x) - odom.yaw)
        w = _limitar(p.kp_w * rumbo, p.w_max)
        if abs(rumbo) >= 0.6:                        # primero girar, luego avanzar
            return SalidaNavegacion(cmd=(0.0, math.copysign(max(abs(w), p.w_min), w)))
        v = p.v_guia if self._i else min(p.kp_v * d, p.v_guia)
        return SalidaNavegacion(cmd=(max(v * math.cos(rumbo) ** 2, p.v_min), w))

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
        cmd = self._hacia_tag(odom, meta)
        if cmd is None:
            self._llego = True
            return llegada
        self._espero = self._espero or estado.fsm.t_en_estado >= p.t_apartarse
        if not self._espero:
            return SalidaNavegacion(cmd=(0.0, 0.0))
        return SalidaNavegacion(cmd=cmd)

    def _hacia_tag(self, odom: Pose, meta) -> tuple[float, float] | None:
        """(v, w) para quedar a `distancia` de `meta` mirándola; None si ya está."""
        p = self.p
        dx, dy = meta[0] - odom.x, meta[1] - odom.y
        restante = math.hypot(dx, dy) - p.distancia
        rumbo = _envolver(math.atan2(dy, dx) - odom.yaw)
        cerca = restante <= p.tolerancia
        if cerca and abs(rumbo) <= p.tolerancia_rumbo:
            return None
        w = _limitar(p.kp_w * rumbo, p.w_max)
        if cerca:                            # ya está a la distancia: solo falta mirarlo
            return 0.0, math.copysign(max(abs(w), p.w_min), w)
        v = 0.0
        if abs(rumbo) < 0.6:                 # primero girar, luego avanzar
            v = max(min(p.kp_v * restante, p.v_max) * math.cos(rumbo) ** 2, p.v_min)
        return v, w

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
