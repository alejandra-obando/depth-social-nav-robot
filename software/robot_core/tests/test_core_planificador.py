"""Mapa de la diagonal y camino de vuelta (core/planificador.py)."""
import math
import time

from robot_core.core.planificador import MapaGlobal, ParamsPlan, planear

RUTA = [(0.2 * k, 0.0) for k in range(41)]          # ida recta de 0 a 8 m


def _mapa(cajas, conocida=True):
    m = MapaGlobal()
    if conocida:
        m.conocidas |= {(i, j) for i in range(-15, 95) for j in range(-15, 16)}
    for cx, cy in cajas:                             # caja de 25 x 25 cm (aprox. 4 x 4 celdas)
        for i in range(round(cx * 10) - 2, round(cx * 10) + 2):
            for j in range(round(cy * 10) - 2, round(cy * 10) + 2):
                m.puntaje[(i, j)] = 5
    return m


def _holgura(camino, cajas):
    return min(math.hypot(x - cx, y - cy) for x, y in camino for cx, cy in cajas)


def test_sin_obstaculos_va_por_la_ruta():
    cam = planear(_mapa([]), (7.5, 0.0), (0.0, 0.0), list(reversed(RUTA)))
    assert cam[-1] == (0.0, 0.0) and max(abs(y) for _, y in cam) < 0.11


def test_muro_elige_el_hueco_ancho_y_no_el_estrecho():
    # muro de 3 cajas en x = 4 (y de -0.55 a 0.55) y otra caja en y = 1.26: hueco de 0.55 m arriba, libre abajo
    cajas = [(4.0, -0.35), (4.0, 0.0), (4.0, 0.35), (4.0, 1.26)]
    cam = planear(_mapa(cajas), (7.5, 0.0), (0.0, 0.0), list(reversed(RUTA)))
    cruce = [y for x, y in cam if abs(x - 4.0) < 0.05]
    assert cruce and all(y < -0.5 for y in cruce)
    assert _holgura(cam, cajas) > 0.15 + ParamsPlan().radio


def test_prefiere_lo_conocido_cerca_de_la_ruta():
    # dos rodeos iguales; solo el de abajo (y < 0) fue visto libre
    m = _mapa([(4.0, 0.0)], conocida=False)
    m.conocidas |= {(i, j) for i in range(-15, 95) for j in range(-15, 2)}
    cam = planear(m, (7.5, 0.0), (0.0, 0.0), list(reversed(RUTA)))
    assert all(y < 0.1 for x, y in cam if abs(x - 4.0) < 0.3)


def test_sin_paso_devuelve_none():
    pared = [(4.0, 0.25 * k) for k in range(-12, 13)]
    m = _mapa(pared)
    assert planear(m, (7.5, 0.0), (0.0, 0.0), list(reversed(RUTA))) is None


def test_el_mapa_no_olvida_y_una_maleta_quitada_desaparece():
    m = MapaGlobal()
    for _ in range(5):
        m.integrar([(40, 0)], [])
    assert (40, 0) in m.ocupadas()
    for _ in range(4):                               # se ve libre en 4 scans seguidos (0.4 s)
        m.integrar([], [(40, 0)])
    assert (40, 0) not in m.ocupadas()


def test_tarda_poco():
    cajas = [(1.8, 0.5), (2.4, -0.4), (3.3, 0.2), (4.0, -0.6), (4.6, 0.6), (5.3, -0.1), (6.0, 0.7), (6.3, -0.6)]
    m = _mapa(cajas)
    t = time.perf_counter()
    for _ in range(5):
        planear(m, (7.5, 0.0), (0.0, 0.0), list(reversed(RUTA)))
    assert (time.perf_counter() - t) / 5 < 0.1      # en el PC; en la Pi ~4 veces más, cada 0.5 s


def test_pegado_a_una_caja_igual_sale_sin_pisarla():
    # el robot quedó a 0.15 m de la caja (menos que el radio): antes no había camino (prueba real del 1 dic)
    cajas = [(4.0, 0.3)]
    m = _mapa(cajas)
    cam = planear(m, (4.0, 0.0), (0.0, 0.0), list(reversed(RUTA)))
    assert cam is not None and cam[-1] == (0.0, 0.0)
    assert not any(m.celda(x, y) in m.ocupadas() for x, y in cam)
