"""GUIDE: la persona va detrás y el PC manda su posición en odom vista con la C270 (tag del pecho)."""
import cv2
import numpy as np
import pytest

from escena_sintetica import ANCHO, ALTO, CX, CY, F, FONDO, _pegar
from estimacion import a_odom
from protocolo import CAM_C270, CAM_D415
from receptor_video import Cuadro
from seguimiento import Config
from seguir import Pipeline
from simulador_streamer import HELLO

S = 1_000_000_000
POSE = (2.0, 1.0, 0.5)
ALTURA_TAG = 1.1                                    # [m] del suelo
HELLO_C270 = {"cams": [HELLO["cams"][0], dict(HELLO["cams"][0], id=1, name="c270")]}


def a_camara(cam, bx, by, h):
    """Punto (x, y) en base_link a la altura h -> (x, y abajo, z) en la cámara trasera (z_cam = 0.151)."""
    rel = np.array([bx - cam.x, by - cam.y, h - 0.151])
    c, s, cp, sp = np.cos(cam.yaw), np.sin(cam.yaw), np.cos(cam.pitch), np.sin(cam.pitch)
    derecha, mira = np.array([s, -c, 0]), np.array([cp * c, cp * s, sp])
    arriba = np.cross(derecha, mira)
    return float(rel @ derecha), float(-(rel @ arriba)), float(rel @ mira)


def imagen(config, *tags):
    """Imagen de la C270 con tags del pecho en base_link: [(id, (x, y))]."""
    img = np.full((ALTO, ANCHO), FONDO, np.uint8)
    for tag_id, (bx, by) in tags:
        x, y, z = a_camara(config.camara_c270, bx, by, ALTURA_TAG)
        _pegar(img, tag_id, 0.0755, x, z, y)
    return img


def cuadro(cam, t, img):
    jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 50])[1].tobytes()
    return Cuadro(cam, 0, t, t, jpg, cv2.imdecode(np.frombuffer(jpg, np.uint8), 0))


def estado(nombre, t):
    return {"fsm": {"estado": nombre, "t_en_estado": 2.0, "congelado": False},
            "odom": [[t - 1 * S, *POSE], [t, *POSE]]}


@pytest.fixture(scope="module")
def config():
    return Config()


def correr(config, nombre, tags, n=10, cam=CAM_C270, t0=10 * S):
    pipe = Pipeline(config, hilos=2)
    s = None
    for k in range(n):
        t = t0 + k * S // 25
        s = pipe.procesar(cuadro(cam, t, imagen(config, *tags)), HELLO_C270, estado(nombre, t), 0.0)
    return pipe, s, t


def test_guide_la_persona_detras_sale_en_odom_desde_base_link(config):
    tags = [(1, (-1.1, 0.0))]                       # a 1.1 m del centro del robot, justo detrás
    _, s, _ = correr(config, "GUIDE", tags)
    esperada = a_odom(POSE, (-1.1, 0.0))
    p = s.persona
    assert p is not None and p["rol"] == "persona_pecho" and not p["predicha"]
    assert np.hypot(p["x"] - esperada[0], p["y"] - esperada[1]) < 0.08
    d = np.hypot(p["x"] - POSE[0], p["y"] - POSE[1])
    assert abs(d - 1.1) < 0.08                      # distancia desde base_link, no desde la cámara
    # Detrás: el producto con el rumbo del robot es negativo.
    assert (p["x"] - POSE[0]) * np.cos(POSE[2]) + (p["y"] - POSE[1]) * np.sin(POSE[2]) < -1.0
    assert p["edad"] < 0.05
    assert (s.vx, s.w) == (0.0, 0.0)


def test_guide_persona_a_un_lado_signo_lateral(config):
    _, s, _ = correr(config, "GUIDE", [(1, (-1.0, 0.2))])    # detrás y a la izquierda del robot
    esperada = a_odom(POSE, (-1.0, 0.2))
    assert np.hypot(s.persona["x"] - esperada[0], s.persona["y"] - esperada[1]) < 0.08


def test_guide_de_dos_tags_toma_el_mas_cercano(config):
    _, s, _ = correr(config, "GUIDE", [(1, (-1.0, 0.0)), (5, (-1.6, 0.0))])
    esperada = a_odom(POSE, (-1.0, 0.0))
    assert np.hypot(s.persona["x"] - esperada[0], s.persona["y"] - esperada[1]) < 0.08


def test_guide_sin_deteccion_la_edad_crece_y_no_inventa(config):
    pipe, s, t = correr(config, "GUIDE", [(1, (-1.1, 0.0))])
    antes = (s.persona["x"], s.persona["y"])
    for k in range(1, 16):
        t += S // 25
        s = pipe.procesar(cuadro(CAM_C270, t, imagen(config)), HELLO_C270, estado("GUIDE", t), 0.0)
    assert (s.persona["x"], s.persona["y"]) == antes
    assert 0.5 < s.persona["edad"] < 0.7 and s.persona["predicha"]


def test_guide_sin_haber_visto_nunca_no_manda_persona(config):
    _, s, _ = correr(config, "GUIDE", [])
    assert s.persona is None and (s.vx, s.w) == (0.0, 0.0)


@pytest.mark.parametrize("nombre", ["FOLLOW", "LOST", "APPROACH", "SIGNAL", "TURN_AROUND", "DONE"])
def test_fuera_de_wait_person_y_guide_no_se_usa_la_c270(config, nombre):
    pipe, s, _ = correr(config, nombre, [(1, (-1.1, 0.0))])
    assert pipe.ultimas_det == [] and s.persona is None and not s.eventos


def test_wait_person_sigue_avisando_persona_detras_con_la_c270(config):
    pipe = Pipeline(config, hilos=2)
    eventos = []
    for k in range(40):
        t = 10 * S + k * S // 25
        s = pipe.procesar(cuadro(CAM_C270, t, imagen(config, (1, (-0.8, 0.0)))), HELLO_C270,
                          estado("WAIT_PERSON", t), 0.0)
        eventos += s.eventos
    assert "PERSONA_DETRAS" in eventos and s.persona is None


def test_guide_ignora_los_cuadros_de_la_d415(config):
    pipe, s, t = correr(config, "GUIDE", [(1, (-1.1, 0.0))])
    s = pipe.procesar(cuadro(CAM_D415, t + S // 25, imagen(config)), HELLO_C270, estado("GUIDE", t), 0.0)
    assert pipe.ultimas_det == [] and s.persona is not None
