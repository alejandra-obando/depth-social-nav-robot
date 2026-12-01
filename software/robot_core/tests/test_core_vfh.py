"""VFH+ en Python puro (core/vfh.py)."""
import math

from robot_core.core.vfh import VFH


def anillo(r, n=72):
    return [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def test_sin_obstaculos_va_al_objetivo_a_toda_velocidad():
    assert VFH()([], 0.7) == (0.7, 1.0)


def test_obstaculos_lejanos_se_ignoran():
    assert VFH()([(2.0, 0.0)], 0.0) == (0.0, 1.0)


def test_obstaculo_de_frente_se_rodea_y_el_objetivo_libre_se_respeta():
    v = VFH()
    d, f = v([(0.5, 0.0)], 0.0)
    assert d is not None and abs(d) > 0.3 and f > 0
    assert VFH()([(0.5, 0.0)], 1.5)[0] == 1.5       # el hueco a la izquierda ya contiene el objetivo


def test_elige_el_lado_del_objetivo():
    assert VFH()([(0.5, 0.0)], 0.2)[0] > 0.3
    assert VFH()([(0.5, 0.0)], -0.2)[0] < -0.3


def test_hueco_menor_que_el_robot_no_pasa():
    # dos postes con 0.40 m entre sí: radio 0.163 + margen 0.10 pide 0.53 m
    d, _ = VFH()([(0.45, 0.2), (0.45, -0.2)], 0.0)
    assert d is None or abs(d) > 0.4
    d, _ = VFH()([(0.45, 0.45), (0.45, -0.45)], 0.0)    # 0.90 m: sí pasa
    assert d == 0.0


def test_todo_bloqueado_devuelve_none():
    assert VFH()(anillo(0.4), 0.0) == (None, 0.0)


def test_velocidad_cae_con_la_cercania_y_se_anula():
    v = VFH()
    assert v([(0.9, 0.0)], 0.0)[1] == 1.0
    d, f = VFH()([(0.7, 0.3)], 0.0)                 # objetivo libre, obstáculo a 0.76 m rozando
    assert d == 0.0 and 0.9 < f < 1.0
    assert VFH()([(0.30, 0.0)], 3.0)[1] == 1.0     # el obstáculo no está en la dirección elegida


def test_histeresis_un_sector_sigue_bloqueado_entre_los_umbrales():
    v = VFH()
    v([(0.5, 0.0)], 0.0)
    k = v._sector(0.0)
    assert v.bloqueado[k]
    v([(0.62, 0.0)], 0.0)                              # entre d_bloqueo (0.55) y d_libre (0.7)
    assert v.bloqueado[k]
    v([(0.8, 0.0)], 0.0)
    assert not v.bloqueado[k]


def test_reiniciar_olvida_la_histeresis():
    v = VFH()
    v([(0.5, 0.0)], 0.0)
    v.reiniciar()
    assert not any(v.bloqueado) and v.previa == 0.0
