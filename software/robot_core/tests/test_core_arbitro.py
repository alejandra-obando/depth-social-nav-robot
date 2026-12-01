"""Árbitro de dos capas (docs/arquitectura_v2.md §7)."""
import pytest

from robot_core.core.arbitro import V_MAX, W_MAX, Orden, arbitrar
from robot_core.core.estado import Autoridad, Modo
from robot_core.core.navegacion import SalidaNavegacion

T = 10_000_000_000
MS = 1_000_000
PASS = SalidaNavegacion()


def arb(autoridad=Autoridad.SEGUIMIENTO, seg=Orden(0.1, 0.2, T), nav=PASS, t_nav=T, t_cmd=T, t_odom=T):
    return arbitrar(T, autoridad, seg, nav, t_nav, t_cmd, t_odom)


def test_pass_deja_pasar_a_la_autoridad():
    d = arb()
    assert (d.vx, d.w, d.origen) == (0.1, 0.2, "SEGUIMIENTO")


def test_timeout_de_seguimiento():
    assert (arb(seg=Orden(0.1, 0.2, T - 300 * MS)).vx) == 0.1
    d = arb(seg=Orden(0.1, 0.2, T - 301 * MS))
    assert (d.vx, d.w) == (0, 0) and d.motivo == "seguimiento no habla"
    assert arb(seg=None).vx == 0


def test_sin_enlace_se_detiene_aunque_navegacion_tenga_la_autoridad():
    nav = SalidaNavegacion(Modo.OVERRIDE, cmd=(0.1, 0.1))
    for t_cmd in (None, T - 301 * MS):
        d = arb(Autoridad.NAVEGACION, nav=nav, t_cmd=t_cmd)
        assert (d.vx, d.w, d.origen) == (0, 0, "enlace")


def test_sin_odometria_se_detiene():
    assert arb(t_odom=None).origen == "sin_odom"
    assert arb(t_odom=T - 501 * MS).origen == "sin_odom"


def test_navegacion_muda_detiene_todo():
    for nav, t in ((None, None), (PASS, T - 301 * MS)):
        d = arb(nav=nav, t_nav=t)
        assert (d.vx, d.w, d.origen) == (0, 0, "navegacion_muda")


@pytest.mark.parametrize("autoridad", list(Autoridad))
def test_stop_gana_siempre(autoridad):
    d = arb(autoridad, nav=SalidaNavegacion(Modo.STOP, cmd=(0.1, 0.1)))
    assert (d.vx, d.w, d.origen) == (0, 0, "STOP")


def test_limit_solo_recorta_vx():
    d = arb(nav=SalidaNavegacion(Modo.LIMIT, v_max=0.05))
    assert (d.vx, d.w, d.modo, d.v_max) == (0.05, 0.2, Modo.LIMIT, 0.05)
    assert arb(nav=SalidaNavegacion(Modo.LIMIT, v_max=0.5)).vx == 0.1
    assert arb(nav=SalidaNavegacion(Modo.LIMIT)).vx == 0.0          # sin v_max: no avanzar
    assert arb(nav=SalidaNavegacion(Modo.LIMIT, v_max=-1.0)).vx == 0.0


def test_override_gana_a_seguimiento():
    d = arb(nav=SalidaNavegacion(Modo.OVERRIDE, cmd=(0.05, -0.5)), seg=None)
    assert (d.vx, d.w, d.origen) == (0.05, -0.5, "OVERRIDE")
    assert arb(nav=SalidaNavegacion(Modo.OVERRIDE)).vx == 0


def test_autoridad_navegacion_y_fsm():
    d = arb(Autoridad.NAVEGACION, nav=SalidaNavegacion(cmd=(0.07, 0.3)))
    assert (d.vx, d.w, d.origen) == (0.07, 0.3, "NAVEGACION")
    assert arb(Autoridad.NAVEGACION).vx == 0                        # el stub no da comando
    d = arb(Autoridad.FSM, nav=SalidaNavegacion(cmd=(0.07, 0.3)))
    assert (d.vx, d.w) == (0, 0)


def test_saturacion_y_no_finitos():
    d = arb(seg=Orden(1.0, -9.0, T))
    assert (d.vx, d.w) == (V_MAX, -W_MAX)
    d = arb(seg=Orden(float("nan"), float("inf"), T))
    assert (d.vx, d.w) == (0, 0)
