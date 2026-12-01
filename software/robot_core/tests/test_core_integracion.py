"""Núcleo completo (navegación social + FSM + árbitro) con un robot uniciclo y un LiDAR simulado."""
import math

import pytest

from robot_core.core.estado import Estado, Persona, Pose
from robot_core.core.eventos import Evento, Tipo
from robot_core.core.fsm import FSM
from robot_core.core.navegacion import Barrido
from robot_core.core.nucleo import CmdSeguimiento, Nucleo

DT = 0.05
MS = 1_000_000
N = 450
INC = 2 * math.pi / N
LASER_X = 0.089
RADIO_OBJ = 0.15


def _env(a):
    return math.atan2(math.sin(a), math.cos(a))


def barrido_mundo(t, x, y, yaw, objetos):
    """LD19 (x 0.089, yaw -90°) en la pose (x, y, yaw) con columnas (cx, cy) de radio RADIO_OBJ."""
    sx, sy = x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw)
    rangos = []
    for i in range(N):
        a = yaw - math.pi - math.pi / 2 + i * INC
        dx, dy = math.cos(a), math.sin(a)
        mejor = math.inf
        for cx, cy in objetos:
            fx, fy = cx - sx, cy - sy
            b = fx * dx + fy * dy
            disc = b * b - (fx * fx + fy * fy - RADIO_OBJ ** 2)
            if disc >= 0 and b - math.sqrt(disc) > 0:
                mejor = min(mejor, b - math.sqrt(disc))
        rangos.append(mejor if mejor < 8.0 else math.inf)
    return Barrido(t, -math.pi, INC, 0.05, 12.0, rangos)


class Mundo:
    """El PC manda cmd (0, 0) (o un seguidor simple) y la persona que se le indique."""

    def __init__(self, estado=Estado.FOLLOW, pose=(0.0, 0.0, 0.0), objetos=(), esquina=(2.6, 0.0),
                 inicio=None, persona=None):
        self.n = Nucleo(fsm=FSM(estado))
        self.t = 1_000_000_000
        self.x, self.y, self.yaw = pose
        self.objetos, self.esquina = list(objetos), esquina     # esquina None: el PC no la avisa
        self.persona = persona              # (x, y) | None
        self.seguir = False                 # el PC sigue a la persona (FOLLOW)
        self.sigue_atras = False            # la persona camina detrás del robot (GUIDE)
        self.detras = False
        self.voces, self.hist = [], []
        self.eventos = []
        if inicio is not None:
            self.n.recibir_evento(Evento(Tipo.ESQUINA_VISTA, {"rol": "esquina_inicio", "x": inicio[0],
                                                              "y": inicio[1]}), self.t, self.t)

    def paso(self):
        self.t += 50 * MS
        self.n.recibir_odom(Pose(self.t, self.x, self.y, _env(self.yaw)))
        if self.t % (100 * MS) == 0:
            self.n.recibir_scan(barrido_mundo(self.t, self.x, self.y, self.yaw, self.objetos))
        estado = self.n.estado.fsm.estado
        if self.sigue_atras and estado == Estado.GUIDE and self.persona is not None:
            px, py = self.x - 0.7 * math.cos(self.yaw), self.y - 0.7 * math.sin(self.yaw)
            dx, dy = px - self.persona[0], py - self.persona[1]
            d = math.hypot(dx, dy)
            k = min(0.3 * DT, d) / d if d else 0.0
            self.persona = (self.persona[0] + dx * k, self.persona[1] + dy * k)
        vx, w, persona = 0.0, 0.0, None
        if self.persona is not None:
            persona = Persona(self.persona[0], self.persona[1], 0.0, 0.0, 0.05, "persona_espalda", False)
            if self.seguir and estado == Estado.FOLLOW:
                dx, dy = self.persona[0] - self.x, self.persona[1] - self.y
                vx = max(0.0, min(0.19, 0.6 * (math.hypot(dx, dy) - 0.9)))
                w = max(-1.0, min(1.0, 1.4 * _env(math.atan2(dy, dx) - self.yaw)))
        self.n.recibir_cmd(CmdSeguimiento(vx, w, self.t - 60 * MS, persona), self.t)
        ev = []
        if estado in (Estado.FOLLOW, Estado.APPROACH) and self.esquina is not None:
            ev.append(Evento(Tipo.ESQUINA_VISTA, {"rol": "esquina_lejana", "x": self.esquina[0],
                                                  "y": self.esquina[1]}))
        if self.detras and estado == Estado.WAIT_PERSON:
            ev.append(Evento(Tipo.PERSONA_DETRAS))
        for e in ev:
            self.n.recibir_evento(e, self.t - 60 * MS, self.t)
        s = self.n.tick(self.t)
        self.voces += s.voces
        c = s.estado.cmd_final
        self.yaw += c.w * DT
        self.x += c.vx * DT * math.cos(self.yaw)
        self.y += c.vx * DT * math.sin(self.yaw)
        self.hist.append((s.estado.fsm.estado, c.vx, c.w, c.origen, s.estado.seguridad.modo,
                          self.x, self.y, min([math.hypot(self.x - ox, self.y - oy) for ox, oy in self.objetos],
                                              default=9.9)))
        return s.estado

    def hasta(self, estado, limite=60.0):
        for _ in range(round(limite / DT)):
            e = self.paso()
            if e.fsm.estado == estado:
                return e
        raise AssertionError(f"no llegó a {estado}: {e.fsm.estado}, pose={self.x:.2f},{self.y:.2f}, cmd={e.cmd_final}")

    def correr(self, seg):
        for _ in range(round(seg / DT)):
            e = self.paso()
        return e

    def estados(self):
        out = []
        for h in self.hist:
            if not out or out[-1] != h[0]:
                out.append(h[0])
        return out

    def distancia_a(self, p):
        return math.hypot(p[0] - self.x, p[1] - self.y)


# La huella mide ±0.153 m: más cerca que esto del centro de la columna es chocar con ella.
CHOQUE = RADIO_OBJ + 0.153


def test_recorrido_completo_con_obstaculos_en_ida_y_vuelta():
    m = Mundo(objetos=[(1.2, 0.05)], esquina=(2.6, 0.0), persona=(-0.7, 0.0))
    m.sigue_atras = m.detras = True
    m.hasta(Estado.DONE, 200.0)
    assert [e for e in m.estados() if e != Estado.BLOQUEADO_DINAMICO] == [
        Estado.APPROACH, Estado.SIGNAL, Estado.TURN_AROUND, Estado.WAIT_PERSON, Estado.GUIDE, Estado.DONE]
    assert min(h[7] for h in m.hist) > CHOQUE
    assert math.hypot(m.x, m.y) < 0.3 and m.voces[-1] == "fin"
    quieto = (m.x, m.y, m.yaw)
    m.correr(3.0)
    assert (m.x, m.y, m.yaw) == quieto and m.n.estado.fsm.estado == Estado.DONE
    assert max(h[1] for h in m.hist) <= 0.15 + 1e-9 and max(abs(h[2]) for h in m.hist) <= 0.5 + 1e-9


def test_guide_rodea_un_estatico_llega_y_emite_inicio_alcanzado():
    m = Mundo(Estado.GUIDE, pose=(2.5, 0.0, math.pi), objetos=[(1.2, 0.0)], inicio=(0.0, 0.0), persona=(3.2, 0.0))
    m.sigue_atras = True
    e = m.hasta(Estado.DONE, 90.0)
    assert math.hypot(m.x, m.y) < 0.3 and m.voces == ["fin"]       # sin "sigueme": entró directo
    assert min(h[7] for h in m.hist) > CHOQUE
    assert max(abs(h[6]) for h in m.hist) > 0.2                    # se desvió del camino recto
    assert max(h[1] for h in m.hist) <= 0.15 + 1e-9 and e.cmd_final.vx == 0


def test_guide_sin_tag_de_inicio_usa_donde_arranco_el_robot():
    m = Mundo(pose=(0.0, 0.0, 0.0), persona=(-0.7, 0.0))
    m.correr(0.2)                                  # fija el origen
    m.n.fsm.estado = Estado.GUIDE
    m.x, m.y, m.yaw = 1.5, 0.3, math.pi
    m.persona = (2.2, 0.3)
    m.sigue_atras = True
    m.hasta(Estado.DONE, 60.0)
    assert math.hypot(m.x, m.y) < 0.3


def test_guide_con_la_persona_lejos_se_detiene_y_reanuda_a_menos_de_1_m():
    m = Mundo(Estado.GUIDE, pose=(2.5, 0.0, math.pi), inicio=(0.0, 0.0), persona=(3.2, 0.0))
    m.correr(1.0)
    assert m.x < 2.45                                              # normal a 0.7 m: avanza
    m.persona = (m.x + 1.5, m.y)                                   # > 1.3 m
    m.correr(1.0)
    x = m.x
    m.correr(2.0)
    assert m.x == x and m.hist[-1][3] == "STOP"
    m.persona = (m.x + 1.15, m.y)                                  # 1.0-1.3: sigue parada (histéresis)
    m.correr(1.0)
    assert m.x == x
    m.persona = (m.x + 0.9, m.y)
    m.correr(1.0)
    assert m.x < x - 0.05


def test_guide_con_la_persona_a_1_15_m_limita_a_0_06():
    m = Mundo(Estado.GUIDE, pose=(2.5, 0.0, math.pi), inicio=(0.0, 0.0), persona=(3.2, 0.0))
    m.correr(1.0)                                                  # a 0.7 m: reanuda
    for _ in range(round(2.0 / DT)):
        m.persona = (m.x + 1.15, m.y)
        m.paso()
    v = [h[1] for h in m.hist[-20:]]
    assert 0.0 < max(v) <= 0.06 + 1e-9 and m.hist[-1][4].value == "LIMIT"
    for _ in range(round(2.0 / DT)):
        m.persona = (m.x + 0.8, m.y)
        m.paso()
    assert max(h[1] for h in m.hist[-20:]) > 0.1


def test_guide_con_la_persona_perdida_se_detiene():
    m = Mundo(Estado.GUIDE, pose=(2.5, 0.0, math.pi), inicio=(0.0, 0.0), persona=(3.2, 0.0))
    m.correr(1.0)
    m.persona = None
    m.correr(1.0)                                                  # caduca a los 0.5 s
    x = m.x
    m.correr(2.0)
    assert m.x == x and m.n.estado.fsm.estado == Estado.GUIDE


def test_guide_ignora_los_eventos_de_seguimiento():
    m = Mundo(Estado.GUIDE, pose=(2.5, 0.0, math.pi), inicio=(0.0, 0.0), persona=(3.2, 0.0))
    for e in (Tipo.PERSONA_PERDIDA, Tipo.PERSONA_LEJOS, Tipo.PERSONA_DETRAS, Tipo.ESQUINA_VISTA):
        m.n.recibir_evento(Evento(e), m.t, m.t)
    m.correr(1.0)
    assert m.n.estado.fsm.estado == Estado.GUIDE and m.voces == []


def test_follow_con_obstaculo_estatico_usa_override_y_vuelve_a_pass():
    m = Mundo(objetos=[(1.0, 0.0)], persona=(3.0, 0.0), esquina=None)
    m.correr(1.5)                                                  # la grilla ve la columna ya estática
    m.seguir = True
    m.correr(30.0)
    assert m.n.estado.fsm.estado == Estado.FOLLOW
    assert any(h[3] == "OVERRIDE" for h in m.hist)
    assert min(h[7] for h in m.hist) > CHOQUE
    assert m.hist[-1][3] == "SEGUIMIENTO" and m.x > 1.5
    assert max(h[1] for h in m.hist if h[3] == "OVERRIDE") <= 0.12 + 1e-9


def test_follow_sin_persona_fresca_no_hace_override():
    m = Mundo(objetos=[(0.7, 0.0)], persona=(3.0, 0.0), esquina=None)
    m.correr(1.5)
    m.persona = None
    m.correr(2.0)
    assert not any(h[3] == "OVERRIDE" for h in m.hist[-30:])


def test_approach_con_obstaculo_lo_rodea_y_no_repite_la_espera_tras_un_bloqueo():
    m = Mundo(objetos=[(1.0, 0.0)], esquina=(2.6, 0.0))
    m.hasta(Estado.SIGNAL, 80.0)
    assert min(h[7] for h in m.hist) > CHOQUE
    # la espera inicial de 5 s se cumple una sola vez
    quieto = [h for h in m.hist if h[0] == Estado.APPROACH and h[1] == 0 and h[2] == 0]
    assert len(quieto) < round(7.0 / DT)
