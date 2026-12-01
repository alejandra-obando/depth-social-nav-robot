"""Transiciones de la FSM (docs/arquitectura_v2.md §6 y §8)."""
import pytest

from robot_core.core.estado import AUTORIDAD, Estado
from robot_core.core.eventos import Evento, Tipo
from robot_core.core.fsm import CAMARA, FSM, STUBS

DT = 0.05


def ev(*tipos):
    return [Evento(t) for t in tipos]


def correr(f, segundos, eventos=()):
    """Avanza a 20 Hz; devuelve [(t, voz)]."""
    out = []
    for i in range(round(segundos / DT)):
        out += [(round((i + 1) * DT, 2), v) for v in f.paso(DT, eventos)]
    return out


def test_arranca_en_follow_y_dice_guiame_una_sola_vez():
    f = FSM()
    assert f.estado == Estado.FOLLOW
    assert f.paso(DT, ev(Tipo.PERSONA_VISTA)) == ["guiame"]
    assert f.paso(DT, ev(Tipo.PERSONA_VISTA)) == []
    assert f.estado == Estado.FOLLOW


def test_follow_lost_follow():
    f = FSM()
    f.paso(DT, ev(Tipo.PERSONA_PERDIDA))
    assert (f.estado, f.previo, f.t_en_estado) == (Estado.LOST, Estado.FOLLOW, 0.0)
    assert f.paso(DT, ev(Tipo.PERSONA_VISTA)) == ["encontrado"]
    assert (f.estado, f.previo) == (Estado.FOLLOW, Estado.LOST)


def test_lost_habla_a_los_1_5_s_y_repite_cada_5():
    f = FSM(Estado.LOST)
    assert correr(f, 12.0) == [(1.5, "perdido"), (6.5, "perdido"), (11.5, "perdido")]
    assert f.estado == Estado.LOST


def test_oclusion_corta_no_llega_a_decir_perdido():
    f = FSM()
    f.paso(DT, ev(Tipo.PERSONA_PERDIDA))
    assert correr(f, 1.0) == []
    assert f.paso(DT, ev(Tipo.PERSONA_VISTA)) == ["encontrado"]


def test_reentrar_en_lost_reinicia_los_temporizadores():
    f = FSM(Estado.LOST)
    correr(f, 3.0)
    f.paso(DT, ev(Tipo.PERSONA_VISTA))
    f.paso(DT, ev(Tipo.PERSONA_PERDIDA))
    assert correr(f, 2.0) == [(1.5, "perdido")]


def test_lejos_habla_con_pausa_y_no_cambia_de_estado():
    f = FSM()
    voces = correr(f, 11.0, ev(Tipo.PERSONA_LEJOS))
    assert [v for _, v in voces] == ["lejos"] * 3 and f.estado == Estado.FOLLOW
    assert voces[1][0] - voces[0][0] == pytest.approx(5.0, abs=0.06)


def test_lejos_se_ignora_en_lost():
    f = FSM(Estado.LOST)
    assert f.paso(DT, ev(Tipo.PERSONA_LEJOS)) == []


def test_signal_entra_con_voz_y_sale_a_los_3_s():
    f = FSM(Estado.APPROACH)
    assert f.paso(DT, ev(Tipo.ESQUINA_ALCANZADA)) == ["esquina"]
    assert f.estado == Estado.SIGNAL
    correr(f, 2.9)
    assert f.estado == Estado.SIGNAL
    correr(f, 0.1)
    assert f.estado == Estado.TURN_AROUND


def test_signal_ignora_eventos_de_seguimiento():
    f = FSM(Estado.SIGNAL)
    f.paso(DT, ev(Tipo.PERSONA_PERDIDA, Tipo.PERSONA_VISTA))
    assert f.estado == Estado.SIGNAL


def test_navegacion_gana_a_seguimiento_en_el_mismo_tick():
    f = FSM()
    f.paso(DT, [Evento(Tipo.PERSONA_PERDIDA), Evento(Tipo.ESQUINA_LIDAR)])
    assert f.estado == Estado.APPROACH


@pytest.mark.parametrize("inicial", [Estado.FOLLOW, Estado.LOST])
@pytest.mark.parametrize("rol", ["esquina_inicio", "esquina_lejana"])
def test_cualquier_esquina_avisada_lleva_a_approach(inicial, rol):
    f = FSM(inicial)
    assert f.paso(DT, [Evento(Tipo.ESQUINA_VISTA, {"rol": rol})]) == ["apartate"]
    assert f.estado == Estado.APPROACH


def test_maniobra_completa_estados_y_voces():
    f = FSM(Estado.APPROACH)
    assert [v for _, v in correr(f, 33.0)] == ["apartate", "apartate"]         # a los 22 y 32 s
    assert f.paso(DT, ev(Tipo.ESQUINA_ALCANZADA)) == ["esquina"]
    correr(f, 3.0)
    assert f.estado == Estado.TURN_AROUND
    assert f.paso(DT, ev(Tipo.PERSONA_DETRAS)) == [] and f.estado == Estado.TURN_AROUND
    assert f.paso(DT, ev(Tipo.VUELTA_COMPLETA)) == ["ponte_detras"] and f.estado == Estado.WAIT_PERSON
    assert [v for _, v in correr(f, 12.0)] == ["ponte_detras"] * 2
    assert f.paso(DT, ev(Tipo.PERSONA_DETRAS)) == ["sigueme"] and f.estado == Estado.GUIDE
    assert correr(f, 20.0, ev(Tipo.PERSONA_DETRAS, Tipo.ESQUINA_VISTA, Tipo.PERSONA_PERDIDA)) == []


def test_guide_llega_al_inicio_dice_llegamos_y_en_done_no_cambia_nada():
    f = FSM(Estado.GUIDE)
    assert f.paso(DT, ev(Tipo.INICIO_ALCANZADO)) == ["llegamos"] and f.estado == Estado.DONE
    assert correr(f, 20.0, ev(Tipo.PERSONA_DETRAS, Tipo.PERSONA_PERDIDA, Tipo.INICIO_ALCANZADO)) == []
    assert f.estado == Estado.DONE


def test_bloqueo_en_guide_vuelve_sin_repetir_sigueme():
    f = FSM(Estado.GUIDE)
    assert f.paso(DT, ev(Tipo.OBSTACULO_DINAMICO)) == ["permiso"]
    assert f.paso(DT, [Evento(Tipo.OBSTACULO_LIBRE, {"motivo": "libre"})]) == [] and f.estado == Estado.GUIDE


def test_una_sola_transicion_por_tick():
    f = FSM()
    f.paso(DT, ev(Tipo.PERSONA_PERDIDA, Tipo.PERSONA_VISTA))
    assert f.estado == Estado.LOST


@pytest.mark.parametrize("inicial", [Estado.FOLLOW, Estado.LOST, Estado.SIGNAL])
def test_enlace_caido_congela_y_al_volver_retoma(inicial):
    f = FSM(inicial)
    correr(f, 1.0)
    assert f.paso(DT, ev(Tipo.ENLACE_CAIDO)) == ["sin_conexion"]
    t = f.t_en_estado
    assert correr(f, 20.0) == []
    assert f.paso(DT, ev(Tipo.PERSONA_PERDIDA, Tipo.PERSONA_VISTA, Tipo.ESQUINA_ALCANZADA)) == []
    assert (f.estado, f.t_en_estado, f.congelado) == (inicial, t, True)
    f.paso(DT, ev(Tipo.ENLACE_OK))
    assert not f.congelado and f.estado == inicial and f.t_en_estado == pytest.approx(t + DT)


def test_congelada_en_lost_retoma_el_temporizador():
    f = FSM(Estado.LOST)
    correr(f, 1.0)
    f.paso(DT, ev(Tipo.ENLACE_CAIDO))
    correr(f, 10.0)
    f.paso(DT, ev(Tipo.ENLACE_OK))                      # t = 1.05
    assert correr(f, 1.0) == [(0.45, "perdido")]


def test_enlace_caido_repetido_habla_una_vez_y_ok_junto_a_eventos():
    f = FSM()
    f.paso(DT, ev(Tipo.ENLACE_CAIDO))
    assert f.paso(DT, ev(Tipo.ENLACE_CAIDO)) == []
    f.paso(DT, ev(Tipo.PERSONA_PERDIDA, Tipo.ENLACE_OK))     # el enlace se procesa primero
    assert f.estado == Estado.LOST


def test_tablas_completas_y_stubs_declarados():
    assert set(AUTORIDAD) == set(CAMARA) == set(Estado)
    assert set(Estado) - STUBS == {Estado.FOLLOW, Estado.LOST, Estado.APPROACH, Estado.SIGNAL,
                                   Estado.TURN_AROUND, Estado.WAIT_PERSON, Estado.BLOQUEADO_DINAMICO,
                                   Estado.GUIDE, Estado.DONE}
    assert CAMARA[Estado.FOLLOW] == CAMARA[Estado.LOST] == (1, 25, 25)
    assert CAMARA[Estado.GUIDE] == (3, 3, 25)


# --- BLOQUEADO_DINAMICO ---------------------------------------------------------------------------
@pytest.mark.parametrize("origen", [Estado.FOLLOW, Estado.APPROACH, Estado.GUIDE])
def test_obstaculo_dinamico_bloquea_y_libre_vuelve_al_previo_sin_voz(origen):
    f = FSM(origen)
    assert f.paso(DT, ev(Tipo.OBSTACULO_DINAMICO)) == ["permiso"]
    assert f.estado == Estado.BLOQUEADO_DINAMICO and f.previo == origen
    assert f.paso(DT, [Evento(Tipo.OBSTACULO_LIBRE, {"motivo": "libre"})]) == []
    assert f.estado == origen


def test_bloqueado_en_guide_ignora_persona_no_detras_y_vuelve_a_guide():
    f = FSM(Estado.GUIDE)
    f.paso(DT, ev(Tipo.OBSTACULO_DINAMICO))
    f.paso(DT, ev(Tipo.PERSONA_NO_DETRAS))
    assert f.estado == Estado.BLOQUEADO_DINAMICO
    f.paso(DT, [Evento(Tipo.OBSTACULO_LIBRE, {"motivo": "libre"})])
    assert f.estado == Estado.GUIDE                      # el PC lo reemite si sigue sin verla
    assert f.paso(DT, ev(Tipo.PERSONA_NO_DETRAS)) == ["ponte_detras"] and f.estado == Estado.WAIT_PERSON


def test_bloqueado_ignora_eventos_de_seguimiento():
    f = FSM()
    f.paso(DT, ev(Tipo.OBSTACULO_DINAMICO))
    f.paso(DT, ev(Tipo.PERSONA_PERDIDA, Tipo.ESQUINA_VISTA))
    assert f.estado == Estado.BLOQUEADO_DINAMICO


def test_permiso_se_repite_una_sola_vez_a_los_4_s():
    f = FSM()
    f.paso(DT, ev(Tipo.OBSTACULO_DINAMICO))
    assert correr(f, 6.0) == [(4.0, "permiso")]      # la entrada ya dijo "permiso" una vez


def test_bloqueado_vuelve_solo_a_los_10_s():
    f = FSM(Estado.APPROACH)
    f.paso(DT, ev(Tipo.OBSTACULO_DINAMICO))
    correr(f, 9.8)
    assert f.estado == Estado.BLOQUEADO_DINAMICO
    correr(f, 0.4)
    assert f.estado == Estado.APPROACH


def test_bloqueado_dinamico_con_autoridad_de_navegacion_y_camara_d415():
    from robot_core.core.estado import Autoridad
    assert AUTORIDAD[Estado.BLOQUEADO_DINAMICO] == Autoridad.NAVEGACION
    assert CAMARA[Estado.BLOQUEADO_DINAMICO] == CAMARA[Estado.FOLLOW]


def test_fase_2_espera_a_la_persona_y_termina_en_el_inicio():
    f = FSM(Estado.GUIDE)
    assert f.paso(DT, ev(Tipo.PERSONA_NO_DETRAS)) == ["ponte_detras"] and f.estado == Estado.WAIT_PERSON
    assert f.paso(DT, ev(Tipo.PERSONA_DETRAS)) == ["sigueme"] and f.estado == Estado.GUIDE
    assert f.paso(DT, ev(Tipo.INICIO_ALCANZADO)) == ["llegamos"] and f.estado == Estado.DONE
    assert f.paso(DT, ev(Tipo.PERSONA_NO_DETRAS)) == [] and f.estado == Estado.DONE

