"""Maniobra de la esquina vista desde el PC: avisos del Seguidor y la cadena completa con imágenes
dibujadas (detección real -> protocolo -> núcleo del robot -> robot uniciclo)."""
import math

import cv2
import numpy as np
import pytest

from deteccion import cargar_roles
from escena_sintetica import dibujar
from protocolo import CAM_C270, CAM_D415, HEADER_LEN, pack_cmd, pack_event, unpack_state
from receptor_video import Cuadro
from robot_core import protocolo as pr
from robot_core.core.estado import Estado, Pose
from robot_core.core.nucleo import Nucleo
from seguimiento import Config, ParamsEsquina, VigiaDetras, VigiaEsquina, cargar_config
from seguir import Pipeline
from simulador_streamer import HELLO
from estimacion import MontajeCamara

S = 1_000_000_000
MS = 1_000_000
CAM = MontajeCamara(x=0.163, y=0.0, yaw=0.0, pitch=0.0)


def tags(*puntos, pose=(0.0, 0.0, 0.0)):
    """[(id, rol, (x, y) en base_link)] -> medidas de cámara."""
    return [(i, rol, *CAM.a_camara(p)) for i, rol, p in puntos]


def avisos(vigia, segundos, medidas, t0=0):
    out = []
    for k in range(round(segundos * 25)):
        d = vigia(t0 + k * 40 * MS, (0.0, 0.0, 0.0), medidas)
        if d:
            out.append(d)
    return out


def test_esquina_cercana_se_avisa_en_odom_cada_200_ms():
    v = VigiaEsquina(ParamsEsquina(), CAM)
    a = avisos(v, 2.0, tags((6, "esquina_lejana", (1.5, 0.3))))
    assert len(a) == 10 and v.objetivo == 6
    assert a[-1] == {"rol": "esquina_lejana", "x": 1.5, "y": 0.3}


def test_esquina_lejos_o_rol_no_configurado_no_se_avisa():
    assert avisos(VigiaEsquina(ParamsEsquina(), CAM), 2.0, tags((6, "esquina_lejana", (2.1, 0.0)))) == []
    solo_lejana = VigiaEsquina(ParamsEsquina(), CAM)
    assert avisos(solo_lejana, 2.0, tags((3, "esquina_inicio", (1.0, 0.0)))) == []


def test_deteccion_suelta_de_esquina_no_basta():
    v = VigiaEsquina(ParamsEsquina(), CAM)
    for k in range(20):
        medidas = tags((6, "esquina_lejana", (1.2, 0.0))) if k % 20 < 2 else []
        assert v(k * 40 * MS, (0.0, 0.0, 0.0), medidas) is None


def test_de_dos_esquinas_fija_la_mas_cercana_y_no_cambia():
    v = VigiaEsquina(ParamsEsquina(roles=("esquina_inicio", "esquina_lejana")), CAM)
    a = avisos(v, 1.0, tags((6, "esquina_lejana", (1.6, -0.4)), (3, "esquina_inicio", (1.1, 0.5))))
    assert v.objetivo == 3 and {x["rol"] for x in a} == {"esquina_inicio"}
    assert avisos(v, 1.0, tags((6, "esquina_lejana", (0.6, 0.0))), t0=2 * S) == []


def test_suelta_la_esquina_que_deja_de_ver_y_avisa_la_otra():
    v = VigiaEsquina(ParamsEsquina(roles=("esquina_inicio", "esquina_lejana")), CAM)
    avisos(v, 1.0, tags((3, "esquina_inicio", (1.0, 0.5))))
    a = avisos(v, 1.0, tags((6, "esquina_lejana", (1.2, 0.0))), t0=5 * S)
    assert v.objetivo == 6 and a and {x["rol"] for x in a} == {"esquina_lejana"}


def test_persona_detras_necesita_un_segundo_seguido():
    v = VigiaDetras(ParamsEsquina())
    assert not any(v(k * 40 * MS, [1.0]) for k in range(24))
    assert v(25 * 40 * MS, [1.0])
    v.reiniciar()
    assert not any(v(k * 400 * MS, [1.0]) for k in range(20))      # a saltos no cuenta
    v.reiniciar()
    assert not any(v(k * 40 * MS, [2.5]) for k in range(60))       # demasiado lejos
    assert not any(v(k * 40 * MS, []) for k in range(60))


def test_la_config_distingue_la_esquina_lejana_6_de_la_llegada_3():
    c = cargar_config()
    assert c.esquina.roles == ("esquina_lejana",) and c.esquina.roles_llegada == ("esquina_inicio",)
    r = cargar_roles()
    assert r["esquina_lejana"].ids == (6,) and r["esquina_inicio"].ids == (3,) and c.esquina.exigir_detras


class Mundo:
    """Pipeline real del PC y núcleo real del robot, unidos por los bytes del protocolo."""

    def __init__(self):
        self.pipe = Pipeline(Config(camara=MontajeCamara()), hilos=2)
        self.n = Nucleo()
        self.t = 10 * S
        self.pose = np.zeros(3)
        self.persona = None
        self.atras = False
        self.voces, self.estados = [], []
        self.esquina = (2.6, 0.2)
        self.llegada = None                     # tag 6 en la esquina de inicio
        self.tamano = cargar_roles()["esquina_lejana"].tamano
        self._seq = 0
        self._estado = None

    def paso(self, dt=0.04):
        self.t += int(dt * S)
        self.n.recibir_odom(Pose(self.t, *map(float, self.pose)))
        atras = self.n.estado.fsm.estado in (Estado.WAIT_PERSON, Estado.GUIDE)
        if self.n.estado.fsm.estado == Estado.GUIDE and self._seq % 3 == 0:
            atras = False                       # en el regreso llegan cuadros de las dos cámaras
        cam = CAM_C270 if atras else CAM_D415
        if cam == CAM_D415:
            otros = [(6, self.tamano, self.esquina)]
            if self.llegada:
                otros.append((3, cargar_roles()["esquina_inicio"].tamano, self.llegada))
            img = dibujar(self.persona, self.pose, otros=otros)
        else:                                   # cámara trasera: el pecho, 1 m detrás
            img = dibujar(None, otros=[(1, 0.0755, (1.0, 0.0))] if self.atras else [])
        jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 50])[1].tobytes()
        c = Cuadro(cam, self._seq, self.t, self.t, jpg, cv2.imdecode(np.frombuffer(jpg, np.uint8), 0))
        s = self.pipe.procesar(c, HELLO, self._estado, 0.0)
        for e in s.eventos:
            m = pack_event(e, self.t, s.datos.get(e))
            assert self.n.recibir_evento(*pr.unpack_event(m[HEADER_LEN:]), self.t + 20 * MS)
        m = pack_cmd(s.vx, s.w, self.t, s.persona)
        self.n.recibir_cmd(pr.unpack_cmd(m[HEADER_LEN:]), self.t + 20 * MS)
        r = self.n.tick(self.t + 30 * MS)
        self._seq += 1
        self._estado = unpack_state(pr.pack_state(r.estado, self.n.historial_odom(), self._seq)[HEADER_LEN:])
        self.voces += r.voces
        v, w = r.estado.cmd_final.vx, r.estado.cmd_final.w
        self.pose[2] += w * dt
        self.pose[:2] += v * dt * np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])
        if not self.estados or self.estados[-1] != r.estado.fsm.estado:
            self.estados.append(r.estado.fsm.estado)
        return r.estado

    def hasta(self, estado, limite):
        for _ in range(round(limite / 0.04)):
            if self.paso().fsm.estado == estado:
                return
        raise AssertionError(f"no llegó a {estado}: {self.estados} pose={self.pose}")


@pytest.mark.parametrize("tag_inicio", [None, (-0.8, 0.1)])
def test_el_parcial_completo_ida_a_la_esquina_y_regreso_al_inicio(tag_inicio):
    m = Mundo()
    m.llegada = tag_inicio
    for _ in range(25):                         # la esquina a la vista, pero sin persona: quieto
        m.paso()
    assert m.estados == [Estado.FOLLOW] and np.all(m.pose == 0)
    # La persona camina por delante hacia la esquina.
    for k in range(round(6.0 / 0.04)):
        m.persona = (min(1.0 + 0.15 * k * 0.04, 2.0), 0.45)
        if m.paso().fsm.estado != Estado.FOLLOW:
            break
    assert m.estados[-1] == Estado.APPROACH and m.pose[0] > 0.5
    m.persona = None                            # se hace a un lado
    m.hasta(Estado.SIGNAL, 30.0)
    distancia = math.dist(m.pose[:2], m.esquina)
    assert distancia == pytest.approx(0.5, abs=0.06)
    llegada = m.pose.copy()
    m.hasta(Estado.WAIT_PERSON, 30.0)
    assert m.pose[2] - llegada[2] == pytest.approx(math.pi, abs=0.1)
    assert math.dist(m.pose[:2], llegada[:2]) == pytest.approx(0.5, abs=0.05)
    for _ in range(50):
        assert m.paso().fsm.estado == Estado.WAIT_PERSON
    m.atras = True
    m.hasta(Estado.GUIDE, 4.0)
    assert m.estados == [Estado.FOLLOW, Estado.APPROACH, Estado.SIGNAL, Estado.TURN_AROUND,
                         Estado.WAIT_PERSON, Estado.GUIDE]
    assert [v for v in m.voces if v != "lejos"] == ["guiame", "apartate", "esquina", "ponte_detras", "sigueme"]
    # Fase 2: avanza un poco, la persona se queda atrás y el robot la espera.
    for _ in range(round(3.0 / 0.04)):
        m.paso()
    m.atras = False
    m.hasta(Estado.WAIT_PERSON, 4.0)
    parado = m.pose.copy()
    assert math.dist(parado[:2], (0.0, 0.0)) > 0.4
    for _ in range(50):
        m.paso()
    assert np.allclose(m.pose, parado)
    m.atras = True
    m.hasta(Estado.GUIDE, 4.0)
    m.hasta(Estado.DONE, 60.0)
    if tag_inicio is None:                      # sin tag: donde arrancó, por odometría
        assert math.dist(m.pose[:2], (0.0, 0.0)) <= 0.2
    else:                                       # con tag: a 0.5 m de él y mirándolo
        assert math.dist(m.pose[:2], tag_inicio) == pytest.approx(0.5, abs=0.06)
        rumbo = math.atan2(tag_inicio[1] - m.pose[1], tag_inicio[0] - m.pose[0]) - m.pose[2]
        assert abs(math.atan2(math.sin(rumbo), math.cos(rumbo))) < 0.2
    for _ in range(25):
        assert m.paso().cmd_final.vx == 0.0
    assert m.voces[-1] == "llegamos"
