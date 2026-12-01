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
        self.edad_persona = 0.05            # [s] desde que el PC vio el tag (más: alguien lo tapa)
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
        vx, w, persona, ev = self._pc(estado)
        self.n.recibir_cmd(CmdSeguimiento(vx, w, self.t - 60 * MS, persona), self.t)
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

    def _pc(self, estado):
        """Lo que manda el PC en este paso: (vx, w, persona, eventos). Aquí un seguidor simple; las
        pruebas de pc/tests lo cambian por el Seguidor real del PC."""
        vx, w, persona = 0.0, 0.0, None
        if self.persona is not None:
            persona = Persona(self.persona[0], self.persona[1], 0.0, 0.0, self.edad_persona, "persona_espalda",
                              self.edad_persona > 0.1)
            if self.seguir and estado == Estado.FOLLOW and self.edad_persona < 1.0:
                dx, dy = self.persona[0] - self.x, self.persona[1] - self.y
                vx = max(0.0, min(0.19, 0.6 * (math.hypot(dx, dy) - 0.9)))
                w = max(-1.0, min(1.0, 1.4 * _env(math.atan2(dy, dx) - self.yaw)))
        return vx, w, persona, []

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


def test_recorrido_completo_con_columna_en_la_ida_la_vuelta_pasa_por_el_rodeo():
    m = Mundo(objetos=[(1.2, 0.05)], esquina=(2.6, 0.0), persona=(-0.7, 0.0))
    m.sigue_atras = m.detras = True
    m.hasta(Estado.DONE, 250.0)
    assert [e for e in m.estados() if e != Estado.BLOQUEADO_DINAMICO] == [
        Estado.APPROACH, Estado.SIGNAL, Estado.TURN_AROUND, Estado.WAIT_PERSON, Estado.GUIDE, Estado.DONE]
    assert min(h[7] for h in m.hist) > CHOQUE
    assert math.hypot(m.x, m.y) < 0.3 and m.voces[-1] == "llegamos"
    assert m.voces.count("sigueme") == 1
    ida = [h for h in m.hist if h[0] == Estado.APPROACH]
    vuelta = [h for h in m.hist if h[0] == Estado.GUIDE]
    assert max(abs(h[6]) for h in ida) > 0.2                       # rodeó la columna
    assert max(abs(h[6]) for h in vuelta) > 0.2                    # y la vuelta repite el rodeo
    assert not any(h[3] == "OVERRIDE" for h in vuelta)             # sin VFH: la ruta ya lo evita
    quieto = (m.x, m.y, m.yaw)
    m.correr(3.0)
    assert (m.x, m.y, m.yaw) == quieto and m.n.estado.fsm.estado == Estado.DONE
    assert max(h[1] for h in vuelta) <= 0.15 + 1e-9 and max(abs(h[2]) for h in m.hist) <= 0.5 + 1e-9


def _vuelta_con_ruta(**kw):
    """GUIDE desde (2.5, 0) mirando al inicio (0, 0), con la ruta recta de la fase 1 ya guardada."""
    m = Mundo(Estado.GUIDE, pose=(2.5, 0.0, math.pi), persona=(3.2, 0.0), **kw)
    m.sigue_atras = True
    m.n.navegacion.ruta = [(0.2 * k, 0.0) for k in range(14)]
    return m


def test_guide_con_estatico_nuevo_en_la_ruta_de_vuelta_lo_rodea_y_vuelve_a_la_ruta():
    m = _vuelta_con_ruta()
    m.correr(5.0)                                                  # ya va por la ruta
    assert m.x < 2.2
    m.objetos = [(0.8, 0.0)]                                       # aparece más adelante, fuera del corredor
    m.hasta(Estado.DONE, 120.0)
    assert min(h[7] for h in m.hist) > CHOQUE
    assert max(abs(h[6]) for h in m.hist) > 0.2                    # se desvió de la ruta
    assert math.hypot(m.x, m.y) < 0.3 and m.voces[-1] == "llegamos"   # volvió a la ruta y llegó al inicio
    assert "sigueme" not in m.voces and max(h[1] for h in m.hist) <= 0.15 + 1e-9


def test_guide_con_objeto_dinamico_en_la_ruta_espera_y_sigue_sin_decir_sigueme():
    m = _vuelta_con_ruta()
    m.correr(3.0)
    x = m.x
    m.objetos = [(m.x - 0.55, 0.0)]                                # aparece dentro del corredor
    m.correr(1.5)
    assert m.n.estado.fsm.estado == Estado.BLOQUEADO_DINAMICO
    parado = m.x
    m.correr(1.0)
    assert m.x == parado and parado < x
    m.objetos = []                                                 # se va
    m.correr(2.0)
    assert m.n.estado.fsm.estado == Estado.GUIDE and m.x < parado - 0.05
    assert "sigueme" not in m.voces and m.voces.count("permiso") == 1


def test_guide_ignora_los_eventos_de_seguimiento():
    m = _vuelta_con_ruta()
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


PARED = [(2.70, k * 0.25) for k in range(-4, 5)]                  # 5 cm por delante del tag
EN_L = [(2.75, k * 0.25) for k in range(-3, 4)] + [(2.75 - k * 0.25, 0.55) for k in range(4)]


@pytest.mark.parametrize("soporte", [PARED, EN_L, [(2.60, 0.0)]], ids=["pared", "en_L", "poste"])
def test_approach_no_esquiva_el_soporte_del_tag_de_la_esquina(soporte):
    """completa_1130_204603: a 0.6 m del tag la evasión tomaba su soporte por obstáculo y oscilaba."""
    m = Mundo(esquina=(2.6, 0.0), objetos=soporte, persona=(-0.7, 0.0))
    m.hasta(Estado.SIGNAL, 60.0)
    assert m.distancia_a((2.6, 0.0)) == pytest.approx(0.5, abs=0.05) and abs(m.y) < 0.05
