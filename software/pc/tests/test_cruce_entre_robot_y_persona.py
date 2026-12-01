"""Someone crosses BETWEEN the robot and the person it follows (phase 1), with the PC's real tracker.

The kinematic world of robot_core/tests/escenarios_obstaculos.py, but what the PC sends comes from
`seguimiento.Seguidor` (the code that runs in seguir.py): the person's back tag is "seen" by the D415
when it is inside its field of view and nobody stands in the line of sight. So the loss after
t_perdida (0.4 s), the LOST search and the recovery are the real ones.

    cd software && pc/.venv/bin/python -m pytest pc/tests/test_cruce_entre_robot_y_persona.py -s
"""
import math

import pytest

from estimacion import a_robot
from robot_core.core.estado import Estado, Persona
from robot_core.core.eventos import Evento, Tipo
from robot_core.tests import escenarios_obstaculos as eo
from seguimiento import Seguidor, cargar_config

FOV = math.radians(69.4) / 2        # D415 color, horizontal half angle
ALCANCE = 4.0                       # [m] the 7.5 cm tag is detected up to about here
DEL_PC = {"PERSONA_VISTA", "PERSONA_PERDIDA", "PERSONA_LEJOS", "PERSONA_CERCA"}


class MundoConPC(eo.MundoDiagonal):
    """Phase 1 (until the far corner): the PC is the real Seguidor. Phase 2 keeps the simple model."""

    def __init__(self, esc):
        super().__init__(esc)
        self.seg = Seguidor(cargar_config())
        self.vista_hist = []

    def _pc(self, estado):
        if self.vuelta_lista or estado not in (Estado.FOLLOW, Estado.LOST, Estado.BLOQUEADO_DINAMICO):
            return super()._pc(estado)
        pose = (self.x, self.y, self.yaw)
        medida = None
        rel = a_robot(pose, self.persona)
        visible = (self.edad_persona <= 0.05 + 1e-9 and 0.3 < math.hypot(*rel) < ALCANCE
                   and abs(math.atan2(rel[1], rel[0])) < FOV)
        if visible:
            medida = {0: self.seg.config.camara.a_camara(rel)}
        self.vista_hist.append(visible)
        f = self.n.estado.fsm
        est = {"odom": [[self.t, self.x, self.y, self.yaw]],
               "fsm": {"estado": f.estado.name, "t_en_estado": f.t_en_estado, "congelado": f.congelado}}
        s = self.seg.procesar(self.t, medida, est, 0.0, True)
        persona = Persona(**s.persona) if s.persona else None
        return s.vx, s.w, persona, [Evento(Tipo[e]) for e in s.eventos if e in DEL_PC]


def correr_con_pc(esc, limite=400.0):
    eo.integ.RADIO_OBJ = esc.radio
    m = MundoConPC(esc)
    try:
        m.hasta(Estado.DONE, limite)
        termino = True
    except AssertionError:
        termino = False
    finally:
        eo.integ.RADIO_OBJ = 0.15
    estados = [h[0] for h in m.hist]
    lost = sum(eo.DT for e in estados if e == Estado.LOST)
    giro_buscando = sum(eo.DT for h in m.hist if h[0] == Estado.LOST and abs(h[2]) > 0.2)
    sep = [math.hypot(h[5] - p[0], h[6] - p[1]) for h, p in zip(m.hist, m.persona_hist) if p]
    dp = [min(math.hypot(h[5] - px, h[6] - py) for px, py in tp) - (esc.radio + eo.HUELLA)
          for h, tp in zip(m.hist, m.trans_hist)]
    return m, {"termino": termino, "estado_final": m.n.estado.fsm.estado.name,
               "tiempo_s": round(len(m.hist) * eo.DT, 1), "lost_s": round(lost, 1),
               "girando_buscando_s": round(giro_buscando, 1),
               "bloqueado_s": round(sum(eo.DT for e in estados if e == Estado.BLOQUEADO_DINAMICO), 1),
               "tag_tapado_s": round(m.tapado * eo.DT, 1), "dist_persona_max_m": round(max(sep), 2),
               "holgura_persona_que_cruza_cm": round(100 * min(dp), 1), "voces": m.voces}


# Crosses once, from the robot's right to its left, 0.8 m/s. The followed person walks ~0.9-1.2 m ahead.
_SIN_CAJAS = dict(objetos=[], camino=[(2.0, 0.0), (5.0, 0.0), (7.0, 0.0), (7.4, 0.8)])
CRUCES = [
    # crosses right in front of the robot (inside its stop zone, ~0.55 m from its centre)
    eo.Escenario("cruza_cerca_del_robot", **_SIN_CAJAS,
                 transeuntes=[eo.Transeunte((2.6, -1.2), (2.6, 1.6), fases=("ida",), arranque=0.85, una_vez=True)]),
    # crosses just in front of the followed person (out of the stop zone, inside the line of sight)
    eo.Escenario("cruza_pegado_a_la_persona", **_SIN_CAJAS,
                 transeuntes=[eo.Transeunte((2.6, -1.2), (2.6, 1.6), fases=("ida",), arranque=1.25, una_vez=True)]),
    eo.Escenario("cruza_lento_pegado_a_la_persona", **_SIN_CAJAS,
                 transeuntes=[eo.Transeunte((2.6, -1.2), (2.6, 1.6), vel=0.4, fases=("ida",), arranque=1.25,
                                            una_vez=True)]),
    # stops between the two for 6 s (before: "te perdi" twice and 7 s spinning to search)
    eo.Escenario("se_queda_6s_entre_los_dos", **_SIN_CAJAS,
                 transeuntes=[eo.Transeunte((2.6, -1.2), (2.6, 1.6), fases=("ida",), arranque=1.25, una_vez=True,
                                            quieto_en=(2.6, 0.0, 6.0))]),
]


@pytest.mark.parametrize("esc", CRUCES, ids=[e.nombre for e in CRUCES])
def test_cruce_entre_robot_y_persona(esc):
    m, r = correr_con_pc(esc)
    print("\n", esc.nombre, {k: v for k, v in r.items() if k != "voces"}, "\n voces:", r["voces"])
    assert r["termino"], r["estado_final"]
    assert r["holgura_persona_que_cruza_cm"] > 0              # nobody is hit
    assert r["dist_persona_max_m"] <= 1.5
    assert r["tag_tapado_s"] > 0                              # the scenario really hides the tag
    # the person was only hidden: the robot waits ("permiso"), it does not search spinning
    assert "perdido" not in r["voces"] and r["girando_buscando_s"] == 0 and r["lost_s"] < 0.5
    assert "permiso" in r["voces"]
