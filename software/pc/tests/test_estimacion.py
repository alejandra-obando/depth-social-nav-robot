"""Kalman, interpolación de odometría y geometría, con datos sintéticos."""
import numpy as np
import pytest

from estimacion import HistorialOdom, KalmanPersona, MontajeCamara, a_odom, a_robot, polar

S = 1_000_000_000
MS = 1_000_000


def test_marcos_ida_y_vuelta_y_polar():
    pose = (1.0, 2.0, np.pi / 2)
    p = a_odom(pose, (1.0, 0.0))
    assert p == pytest.approx([1.0, 3.0])
    assert a_robot(pose, p) == pytest.approx([1.0, 0.0])
    d, rumbo = polar((0, 0, 0), (1.0, 1.0))
    assert (d, rumbo) == (pytest.approx(np.sqrt(2)), pytest.approx(np.pi / 4))


def test_montaje_camara():
    m = MontajeCamara(x=0.163, y=0.0, yaw=0.0, pitch=0.0)
    assert m.a_base(0.2, 1.0) == pytest.approx([1.163, -0.2])      # x de cámara + = derecha
    girada = MontajeCamara(x=0.0, y=0.0, yaw=np.pi / 2, pitch=0.0)
    assert girada.a_base(0.0, 1.0) == pytest.approx([0.0, 1.0])


def test_interpola_en_el_instante_del_cuadro():
    h = HistorialOdom()
    h.agregar([[S, 0.0, 0.0, 0.0], [S + 100 * MS, 0.1, 0.0, 0.2]])
    assert h.pose_en(S + 25 * MS) == pytest.approx((0.025, 0.0, 0.05))
    assert h.pose_en(S + 100 * MS) == pytest.approx((0.1, 0.0, 0.2))


def test_interpola_el_yaw_por_el_lado_corto():
    h = HistorialOdom()
    h.agregar([[S, 0, 0, np.pi - 0.05], [S + 100 * MS, 0, 0, -np.pi + 0.05]])
    assert abs(h.pose_en(S + 50 * MS)[2]) == pytest.approx(np.pi)


def test_extrapola_poco_y_luego_nada():
    h = HistorialOdom()
    h.agregar([[S, 0.0, 0, 0], [S + 100 * MS, 0.02, 0, 0]])
    assert h.pose_en(S + 150 * MS)[0] == pytest.approx(0.03)
    assert h.pose_en(S + 400 * MS) is None
    assert h.pose_en(S - 100 * MS) == (0.0, 0, 0)
    assert h.pose_en(S - 400 * MS) is None
    assert HistorialOdom().pose_en(S) is None


def test_muestras_repetidas_huecos_y_recorte():
    h = HistorialOdom(conservar_s=1.0)
    m = [[S + i * 50 * MS, i * 0.001, 0, 0] for i in range(21)]
    h.agregar(m[:15])
    h.agregar(m[10:])                         # cada STATE repite el último segundo
    assert len(h) == 21
    h.agregar([[S + 3 * S, 0.02, 0, 0]])      # hueco de 2 s
    assert h.pose_en(S + 2 * S) is None


def test_salto_de_odometria_o_reloj_atras_vacia_el_historial():
    h = HistorialOdom()
    h.agregar([[10 * S, 3.0, 0, 0]])
    h.agregar([[10 * S + 50 * MS, 0.0, 0, 0]])
    assert h.reinicios == 1 and len(h) == 1
    h.agregar([[2 * S, 0.0, 0, 0]])
    assert h.reinicios == 2 and h.ultima() == (0.0, 0.0, 0.0) and h.t_ultima() == 2 * S


def _caminar(k, n, v=(0.3, -0.1), ruido=0.02, semilla=1):
    rng = np.random.default_rng(semilla)
    for i in range(n):
        t = S + i * 40 * MS
        real = np.array([1.0, 0.0]) + np.array(v) * i * 0.04
        assert k.actualizar(t, real + rng.normal(0, ruido, 2), 1.0)
    return t, real, np.array(v)


def test_kalman_sigue_posicion_y_velocidad():
    k = KalmanPersona()
    t, real, v = _caminar(k, 100)
    assert k.posicion() == pytest.approx(real, abs=0.04)
    assert k.velocidad() == pytest.approx(v, abs=0.1)
    assert k.posicion(t + S // 2) == pytest.approx(real + v * 0.5, abs=0.08)


def test_kalman_no_extrapola_para_siempre():
    k = KalmanPersona(horizonte_s=1.5)
    t, *_ = _caminar(k, 60)
    assert k.posicion(t + 10 * S) == pytest.approx(k.posicion(t + int(1.5 * S)))


def test_kalman_puerta_y_reinicio():
    k = KalmanPersona()
    t, real, _ = _caminar(k, 50)
    assert not k.actualizar(t + 40 * MS, real + [1.5, 1.0], 1.0)
    assert k.posicion() == pytest.approx(real, abs=0.05)
    assert k.actualizar(t + 5 * S, [4.0, 4.0], 1.0)           # tras 3 s empieza de nuevo
    assert k.posicion() == pytest.approx([4.0, 4.0]) and k.velocidad() == pytest.approx([0, 0])
