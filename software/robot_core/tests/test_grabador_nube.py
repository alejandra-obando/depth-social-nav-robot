"""Grabación de la profundidad para el video de la nube (robot_core/grabador_nube.py)."""
import json
import os
import struct
import threading
import time

from robot_core.core.estado import Pose
from robot_core.core.navegacion import Barrido, Profundidad
from robot_core.grabador_nube import GrabadorNube, leer


def _prof(t, w=8, h=4, v=1000):
    return Profundidad(t, w, h, 0.001, struct.pack(f"<{w * h}H", *([v] * (w * h))))


def test_ida_y_vuelta(tmp_path):
    g = GrabadorNube(str(tmp_path))
    scan = Barrido(1, -1.0, 0.5, 0.05, 12.0, (1.0, float("inf"), 2.5))
    g.guardar(_prof(10), Pose(1, 1.5, -0.25, 0.3), "FOLLOW", scan)
    g.guardar(_prof(20, v=2000), Pose(2, 1.6, -0.2, 0.31), "GUIDE", None)
    g.guardar(_prof(30), None, "GUIDE")                  # sin odometría: no se guarda
    g.cerrar()
    regs = list(leer(os.path.join(g.carpeta, "nube.bin")))
    assert [r["t_ns"] for r in regs] == [10, 20] and g.guardados == 2
    r = regs[0]
    assert (r["ancho"], r["alto"], r["estado"]) == (8, 4, "FOLLOW")
    assert abs(r["x"] - 1.5) < 1e-9 and abs(r["yaw"] - 0.3) < 1e-9
    assert struct.unpack("<3f", r["rangos"])[2] == 2.5 and r["incremento"] == 0.5
    assert regs[1]["rangos"] == b"" and struct.unpack("<H", regs[1]["datos"][:2])[0] == 2000
    assert json.load(open(os.path.join(g.carpeta, "info.json")))["hfov_deg"] == 65.0


def test_registro_cortado_a_medias_se_ignora(tmp_path):
    g = GrabadorNube(str(tmp_path))
    for t in range(3):
        g.guardar(_prof(t), Pose(t, 0, 0, 0), "FOLLOW")
    g.cerrar()
    ruta = os.path.join(g.carpeta, "nube.bin")
    with open(ruta, "r+b") as f:
        f.truncate(os.path.getsize(ruta) - 7)            # se apagó la Pi en medio de un cuadro
    assert len(list(leer(ruta))) == 2


def test_nunca_bloquea_el_tick_si_el_disco_se_atrasa(tmp_path, monkeypatch):
    """Con el hilo de escritura atascado, guardar() vuelve enseguida y descarta lo que no cabe."""
    g = GrabadorNube(str(tmp_path), cola=2)
    atasco = threading.Event()
    import robot_core.grabador_nube as gn
    real = gn.empaquetar
    monkeypatch.setattr(gn, "empaquetar", lambda *a: (atasco.wait(), real(*a))[1])
    t0 = time.perf_counter()
    for t in range(50):
        g.guardar(_prof(t), Pose(t, 0, 0, 0), "FOLLOW")
    assert time.perf_counter() - t0 < 0.05
    assert g.descartados >= 47
    atasco.set()
    g.cerrar()
    assert g.guardados + g.descartados == 50


def test_robot_pasa_la_profundidad_al_grabador(tmp_path):
    from robot_core.app import Robot

    class Servidor:
        def recibidos(self):
            return []

        def publicar(self, b):
            pass

        def cerrar(self):
            pass

    class Voz:
        def decir(self, v):
            pass

    class Camaras:
        def __init__(self):
            self.cola = [_prof(5)]

        def profundidad(self):
            return self.cola.pop() if self.cola else None

        def seleccionar(self, *a):
            pass

        def cerrar(self):
            pass

    g = GrabadorNube(str(tmp_path))
    robot = Robot(Servidor(), Voz(), Camaras(), nube=g)
    robot.odom(1, 0.5, 0.0, 0.0)
    robot.paso(2)
    robot.paso(3)                                        # sin cuadro nuevo: no se graba otra vez
    robot.cerrar()
    regs = list(leer(os.path.join(g.carpeta, "nube.bin")))
    assert len(regs) == 1 and abs(regs[0]["x"] - 0.5) < 1e-9
