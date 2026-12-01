"""Full diagonal (phase 1 + phase 2) with several static obstacles (escenarios_obstaculos.py)."""
import pytest

from robot_core.core.estado import Estado
from robot_core.tests import test_core_integracion as integ
from robot_core.tests.escenarios_obstaculos import ESCENARIOS, Escenario, MundoDiagonal, correr


@pytest.mark.parametrize("esc", ESCENARIOS, ids=[e.nombre for e in ESCENARIOS])
def test_diagonal_completa_con_varios_obstaculos_fijos(esc):
    m, r = correr(esc)
    assert r["termino"], r["error"]
    assert r["choques"] == 0 and r["holgura_min_cm"] > 0
    assert r["dist_persona_max_m"] <= 1.5                       # exam rule
    assert r["error_llegada_m"] < 0.3
    assert r["permiso"] == 0                                    # fixed boxes are not "dynamic"
    assert r["voces"][-1] == "llegamos" and r["voces"].count("sigueme") == 1
    assert r["vuelta_girando_quieto_s"] <= 1.0                  # la vuelta no gira en el sitio
    assert r["vuelta_holgura_min_cm"] > 5.0


def test_objeto_que_aparece_junto_a_las_cajas_si_bloquea():
    """The static-cell memory must not hide a real new object in front of the robot."""
    esc = Escenario("dinamico_entre_cajas", objetos=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
                    camino=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)])
    integ.RADIO_OBJ = esc.radio
    try:
        m = MundoDiagonal(esc)
        while m.x < 3.0:
            m.paso()
        m.fijos = m.fijos + [(m.x + 0.55, m.y)]                 # someone steps in front of the robot (paso() rebuilds objetos from fijos)
        bloqueado = False
        for _ in range(40):
            if m.paso().fsm.estado == Estado.BLOQUEADO_DINAMICO:
                bloqueado = True
                break
        assert bloqueado and "permiso" in m.voces
    finally:
        integ.RADIO_OBJ = 0.15
