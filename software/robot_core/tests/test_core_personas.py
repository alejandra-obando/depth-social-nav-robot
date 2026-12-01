"""People walking across the room (the exam has 2 or 3): full phase 1 + 2 (escenarios_obstaculos.py)
and the case that broke it: someone standing still who starts walking in front of the robot."""
import pytest

from robot_core.core.estado import Estado, Persona
from robot_core.core.eventos import Tipo
from robot_core.tests.escenarios_obstaculos import ESCENARIOS_PERSONAS, correr
from robot_core.tests.test_core_navegacion_social import DT, Banco


@pytest.mark.parametrize("esc", ESCENARIOS_PERSONAS, ids=[e.nombre for e in ESCENARIOS_PERSONAS])
def test_diagonal_completa_con_personas_cruzando(esc):
    m, r = correr(esc)
    assert r["termino"], r["error"]
    assert r["choques"] == 0 and r["choques_personas"] == 0
    assert r["dist_persona_max_m"] <= 1.5                       # exam rule
    assert r["error_llegada_m"] < 0.3
    assert r["voces"][-1] == "llegamos" and r["voces"].count("sigueme") == 1
    if "cruza_delante" in esc.nombre:                           # crosses in its path: stops and asks
        assert r["permiso"] >= 1 and r["bloqueado_s"] > 0


def _arranca_delante(sin_seguimiento_de_manchas=False):
    """Robot still at the origin facing +x, following a person 3 m ahead. Someone stands 1 m to its
    right for 3 s (its cells become ESTATICAS) and then walks across, 0.55 m in front of the robot."""
    b = Banco(Estado.FOLLOW, persona=Persona(3.0, 0.0, 0.0, 0.0, 0.05, "persona_espalda", False))
    if sin_seguimiento_de_manchas:
        b.nav._moviles = lambda nuevas, t: []
    b.objetos = [(0.55, -1.0, 0.15)]
    b.correr(3.0)
    for k in range(60):                                         # 0.8 m/s towards +y, 3 s
        b.objetos = [(0.55, -1.0 + 0.8 * DT * (k + 1), 0.15)]
        b.paso()
    return b


def test_alguien_quieto_que_echa_a_andar_delante_bloquea_y_pide_permiso():
    assert Tipo.OBSTACULO_DINAMICO in _arranca_delante().tipos()


def test_sin_seguir_las_manchas_lo_tomaba_por_una_caja():
    """The case of the 1 Dec simulation: without tracking, the walker inherits ESTATICA cell by cell."""
    assert Tipo.OBSTACULO_DINAMICO not in _arranca_delante(sin_seguimiento_de_manchas=True).tipos()


def _tapada(predicha):
    """Persona 1.8 m ahead; someone stands still 1.1 m ahead, out of the 0.6 m stop corridor."""
    b = Banco(Estado.FOLLOW, persona=Persona(1.8, 0.0, 0.0, 0.0, 0.05, "persona_espalda", False))
    b.objetos = [(1.1, 0.0, 0.15)]
    b.correr(2.0)                                               # it is there before: ESTATICA, no stop
    b.persona = Persona(1.8, 0.0, 0.0, 0.0, 0.6, "persona_espalda", predicha)
    b.correr(0.3)
    return b


def test_si_el_pc_deja_de_ver_el_tag_y_hay_alguien_en_medio_espera_y_pide_permiso():
    b = _tapada(predicha=True)
    assert any(e.tipo == Tipo.OBSTACULO_DINAMICO and e.datos.get("motivo") == "tapa_a_la_persona"
               for _, e in b.eventos)


def test_si_el_pc_la_sigue_viendo_lo_que_hay_en_medio_no_bloquea():
    assert Tipo.OBSTACULO_DINAMICO not in _tapada(predicha=False).tipos()
