"""Lógica de FOLLOW, LOST y recuperación con datos sintéticos (sin imágenes ni sockets).

El banco usa la FSM real de robot_core alimentada con los eventos del Seguidor.
"""
import numpy as np
import pytest

from estimacion import MontajeCamara, a_robot
from robot_core.core.arbitro import V_MAX, W_MAX
from robot_core.core.estado import Estado
from robot_core.core.eventos import Evento, Tipo
from robot_core.core.fsm import FSM, T_BUSQUEDA
from seguimiento import AQUI, Config, Seguidor, cargar_config

S = 1_000_000_000
MS = 1_000_000
DT = 0.04                                   # 25 fps
CAM = MontajeCamara(x=0.163, y=0.0, yaw=0.0, pitch=0.0)


class Banco:
    """Cierra el lazo: persona en odom -> medida de cámara -> Seguidor -> robot uniciclo + FSM."""

    def __init__(self, mover=True, retardo=0, tau_motor=0.0, ruido=0.0):
        self.cola = [(0.0, 0.0)] * retardo      # cuadros entre decidir un cmd y aplicarlo
        self.tau, self.vel = tau_motor, np.zeros(2)
        self.ruido, self.rng = ruido, np.random.default_rng(3)
        self.s = Seguidor(Config(camara=CAM))
        self.fsm = FSM()
        self.pose = np.zeros(3)
        self.t = 10 * S
        self.persona = None                 # (x, y) en odom o None (no se ve)
        self.mover = mover
        self.voces, self.eventos, self.salidas = [], [], []
        self._odom = [[self.t, 0.0, 0.0, 0.0]]
        self.edad_estado = 0.0

    def estado(self):
        return {"fsm": {"estado": self.fsm.estado.value, "t_en_estado": self.fsm.t_en_estado,
                        "congelado": self.fsm.congelado}, "odom": self._odom}

    def medida(self):
        if self.persona is None:
            return None
        b = a_robot(self.pose, self.persona) - (CAM.x, CAM.y)
        if b[0] < 0.2 or abs(np.arctan2(b[1], b[0])) > np.radians(28) or np.hypot(*b) > 2.3:
            return None
        b = b + self.rng.normal(0, self.ruido, 2)
        return {0: (float(-b[1]), float(b[0]))}

    def cuadro(self, hay_imagen=True):
        self.t += int(DT * S)
        self._odom.append([self.t, *map(float, self.pose)])
        self._odom = self._odom[-25:]
        r = self.s.procesar(self.t, self.medida(), self.estado(), self.edad_estado, hay_imagen)
        self.voces += self.fsm.paso(DT, [Evento(Tipo(e)) for e in r.eventos])
        self.eventos += r.eventos
        self.salidas.append(r)
        if self.mover:
            self.cola.append((r.vx, r.w))
            self.vel += (np.array(self.cola.pop(0)) - self.vel) * min(DT / max(self.tau, DT), 1.0)
            self.pose[2] += self.vel[1] * DT
            self.pose[:2] += self.vel[0] * DT * np.array([np.cos(self.pose[2]), np.sin(self.pose[2])])
        return r

    def correr(self, segundos, persona=...):
        """`persona`: (x, y), None o función de t (s desde el inicio de este tramo)."""
        for i in range(round(segundos / DT)):
            if persona is not ...:
                self.persona = persona(i * DT) if callable(persona) else persona
            r = self.cuadro()
        return r

    def distancia(self):
        return float(np.hypot(*(np.array(self.persona) - self.pose[:2])))


def test_la_config_del_yaml_carga_y_es_coherente_con_el_robot():
    p = cargar_config(AQUI / "seguimiento.yaml").params      # el yaml es donde se ajusta
    assert p.t_avance == T_BUSQUEDA                           # la voz "Te perdí" y el giro, a la vez
    assert 0 < p.v_max <= V_MAX and 0 < p.w_max <= W_MAX


def test_sin_persona_nunca_se_mueve_ni_emite_nada():
    b = Banco()
    b.correr(20.0, None)
    assert all(r.vx == 0 and r.w == 0 and r.persona is None for r in b.salidas)
    assert b.eventos == [] and b.fsm.estado == Estado.FOLLOW and b.voces == []


def test_detecciones_sueltas_no_adquieren():
    b = Banco()
    for _ in range(10):
        b.correr(2 * DT, (1.2, 0.0))
        b.correr(DT, None)
    assert b.eventos == [] and all(r.vx == 0 for r in b.salidas)


def test_adquiere_con_3_cuadros():
    b = Banco()
    b.correr(2 * DT, (1.2, 0.0))
    assert b.eventos == []
    r = b.cuadro()
    assert r.eventos == ["PERSONA_VISTA"] and b.voces == ["guiame"]
    assert r.persona["x"] == pytest.approx(1.2, abs=0.01) and not r.persona["predicha"]


def test_follow_converge_a_0_9_sin_oscilar():
    b = Banco()
    b.correr(25.0, (1.15, 0.25))
    assert b.distancia() == pytest.approx(0.9, abs=0.07)
    assert abs(np.arctan2(*(np.array(b.persona) - b.pose[:2])[::-1]) - b.pose[2]) < 0.08
    v = np.array([r.vx for r in b.salidas])
    w = np.array([r.w for r in b.salidas])
    assert v.max() <= 0.19 and np.abs(w).max() <= 1.0
    assert np.abs(np.diff(v)).max() <= 0.8 * DT + 1e-9 and np.abs(np.diff(w)).max() <= 3.0 * DT + 1e-9
    assert (np.diff(np.sign(w[np.abs(w) > 0.02])) != 0).sum() <= 1          # sin serpenteo
    assert b.fsm.estado == Estado.FOLLOW and np.all(v[-50:] < 0.05)


def test_follow_sin_oscilar_con_retardo_rampa_del_motor_y_ruido():
    # 0.2 s de enlace + 0.3 s de constante de tiempo del motor + 1 cm de ruido en el tag.
    b = Banco(retardo=5, tau_motor=0.3, ruido=0.01)
    b.correr(30.0, (1.2, 0.45))
    rumbos = np.arctan2(*(np.array(b.persona) - b.pose[:2])[::-1]) - b.pose[2]
    assert b.distancia() == pytest.approx(0.9, abs=0.1) and abs(rumbos) < 0.1
    w = np.array([r.w for r in b.salidas])
    assert (np.diff(np.sign(w[np.abs(w) > 0.08])) != 0).sum() <= 1
    assert np.abs(w[-250:]).max() < 0.1 and max(r.vx for r in b.salidas[-250:]) < 0.06
    b.correr(20.0, lambda t: (1.2 + 0.15 * t, 0.45))          # y caminando
    assert 0.85 < b.distancia() < 1.25 and b.fsm.estado == Estado.FOLLOW
    assert np.std([r.vx for r in b.salidas[-200:]]) < 0.02


def test_follow_persona_caminando_a_velocidad_del_robot():
    b = Banco()
    b.correr(30.0, lambda t: (1.0 + 0.15 * t, 0.0))
    assert 0.85 < b.distancia() < 1.2
    assert "PERSONA_LEJOS" not in b.eventos and "lejos" not in b.voces
    assert np.std([r.vx for r in b.salidas[-250:]]) < 0.015


def test_demasiado_cerca_no_avanza_ni_retrocede():
    b = Banco()
    r = b.correr(3.0, (0.7, 0.0))
    assert r.vx == 0.0 and b.pose[0] == pytest.approx(0.0, abs=1e-3)


def test_persona_rapida_emite_lejos_y_luego_cerca():
    b = Banco()
    b.correr(2.0, (1.0, 0.0))
    b.correr(2.5, lambda t: (1.0 + 0.45 * t, 0.0))
    assert "PERSONA_LEJOS" in b.eventos and b.voces.count("lejos") == 1
    assert b.fsm.estado == Estado.FOLLOW
    quieta = tuple(b.persona)
    b.correr(8.0, quieta)
    assert "PERSONA_CERCA" in b.eventos and not b.s.lejos


def test_mas_de_1_2_m_pero_acercandose_no_avisa():
    b = Banco()
    b.correr(8.0, (1.45, 0.0))              # lejos al principio, pero la distancia baja
    assert "PERSONA_LEJOS" not in b.eventos


def test_parada_a_mas_de_1_5_m_avisa():
    b = Banco(mover=False)
    b.correr(2.0, (1.8, 0.0))
    assert "PERSONA_LEJOS" in b.eventos


def test_falta_de_un_cuadro_no_es_perdida():
    b = Banco()
    b.correr(3.0, (1.3, 0.0))
    b.correr(0.32, None)
    assert b.fsm.estado == Estado.FOLLOW and b.salidas[-1].vx > 0
    assert "PERSONA_PERDIDA" not in b.eventos


def test_oclusion_corta_avanza_a_la_mitad_y_recupera():
    b = Banco()
    b.correr(3.0, (1.4, 0.0))
    b.correr(1.3, None)
    assert b.fsm.estado == Estado.LOST
    r = b.salidas[-1]
    assert r.modo == "avanzar" and r.vx == pytest.approx(0.095, abs=0.01)
    b.persona = (1.4, 0.0)
    r = b.cuadro()                              # un solo tag cerca de la predicción recupera
    assert "PERSONA_VISTA" in r.eventos and b.fsm.estado == Estado.FOLLOW
    assert b.voces == ["guiame", "encontrado"]


def test_oclusion_larga_habla_busca_a_ambos_lados_y_recupera():
    b = Banco()
    b.correr(3.0, (1.3, 0.2))
    b.correr(2.1, None)                         # incluye la rampa de frenado
    pos = b.pose[:2].copy()
    b.correr(0.1)
    lado, centro = b.s.busqueda.lado, b.s.busqueda.centro
    giros = []                                  # giro respecto al centro, positivo hacia el primer lado
    for _ in range(int(32 / DT)):
        r = b.cuadro()
        assert r.modo == "buscar" and r.vx == 0
        giros.append(lado * np.arctan2(np.sin(b.pose[2] - centro), np.cos(b.pose[2] - centro)))
    assert b.fsm.estado == Estado.LOST and b.pose[:2] == pytest.approx(pos)
    assert b.voces.count("perdido") >= 4
    primero = int(np.argmax(np.array(giros) > 1.55))
    assert min(giros[:primero]) > -0.2          # primero hacia un lado, hasta ~100°
    assert max(giros) > 2.35 and min(giros) < -2.35     # al final cubre ±150°
    b.persona = tuple(b.pose[:2] + 1.2 * np.array([np.cos(b.pose[2]), np.sin(b.pose[2])]))
    b.correr(0.2)
    assert b.fsm.estado == Estado.FOLLOW and b.voces[-1] == "encontrado"


@pytest.mark.parametrize("lado", [1, -1])
def test_busca_primero_por_donde_se_fue(lado):
    b = Banco()
    b.correr(3.0, (1.2, 0.0))
    b.correr(0.8, lambda t: (b.pose[0] + 1.1, lado * 0.6 * t))      # cruza hacia un lado
    escondida = (float(b.pose[0] + 0.2), lado * 1.4)                # y acaba a un costado
    b.correr(0.8, None)
    assert b.s.busqueda.lado == lado and b.s.busqueda.seguro
    w = []
    for _ in range(int(10 / DT)):
        b.persona = escondida
        w.append(b.cuadro().w)
        if b.fsm.estado == Estado.FOLLOW:
            break
    assert b.fsm.estado == Estado.FOLLOW and len(w) * DT < 6.0
    assert all(x * lado >= -1e-9 for x in w[:-1])                   # nunca giró para el lado contrario


@pytest.mark.parametrize("lado", [1, -1])
def test_estaba_a_un_costado_de_la_imagen_y_quieta(lado):
    b = Banco(mover=False)
    b.correr(2.0, (1.2, lado * 0.45))
    b.correr(0.6, None)
    assert b.s.busqueda.lado == lado and b.s.busqueda.seguro


def piernas(b, centro, visibles=(0, 4), separacion=0.22):
    """Medidas de los dos tags (id 0 a la izquierda, id 4 a la derecha) de una persona en `centro`."""
    medidas = {}
    for i, dy in ((0, separacion / 2), (4, -separacion / 2)):
        b.persona = (centro[0], centro[1] + dy)
        m = Banco.medida(b)
        if i in visibles and m is not None:
            medidas[i] = m[0]
    return medidas or None


def con_piernas(b, segundos, centro, visibles=(0, 4)):
    for k in range(round(segundos / DT)):
        c = centro(k * DT) if callable(centro) else centro
        m = piernas(b, c, visibles)
        b.medida = lambda: m
        r = b.cuadro()
    return r


def test_dos_piernas_dan_el_centro_y_esconder_una_no_mueve_la_estimacion():
    b = Banco(mover=False)
    con_piernas(b, 2.0, (1.2, 0.0))
    assert b.s.kalman.posicion() == pytest.approx([1.2, 0.0], abs=0.01)
    for visibles in ((4,), (0,), (0, 4), (4,)):
        con_piernas(b, 0.5, (1.2, 0.0), visibles)
        assert b.s.kalman.posicion() == pytest.approx([1.2, 0.0], abs=0.02)
        assert np.linalg.norm(b.s.kalman.velocidad()) < 0.05


def test_se_esconde_una_pierna_y_sale_por_el_otro_lado():
    # Lo visto en la grabación e1_1130_190609: se tapa el tag izquierdo y la persona sale a la izquierda.
    b = Banco()
    con_piernas(b, 3.0, (1.2, 0.0))
    x = float(b.pose[0] + 1.1)
    con_piernas(b, 0.4, (x, 0.0), (4,))
    con_piernas(b, 0.6, lambda t: (x, 0.5 * t), (4,))
    b.medida = lambda: None
    b.correr(0.6, None)
    assert b.s.busqueda.lado == 1 and b.s.busqueda.seguro
    assert b.salidas[-1].w > 0


def test_reaparece_lejos_de_la_prediccion_necesita_3_cuadros():
    b = Banco(mover=False)
    b.correr(2.0, (1.2, 0.5))
    b.correr(1.0, None)
    b.persona = (1.4, -0.6)                     # a 1.1 m de la predicción
    b.cuadro()
    b.cuadro()
    assert b.fsm.estado == Estado.LOST
    b.cuadro()
    assert b.fsm.estado == Estado.FOLLOW
    assert b.s.kalman.posicion() == pytest.approx([1.4, -0.6], abs=0.02)


def test_hueco_de_video_no_declara_perdida():
    b = Banco()
    b.correr(2.0, (1.2, 0.0))
    b.persona = None
    b.t += 5 * S                                # 5 s sin cuadros (corte de WiFi)
    b._odom = [[b.t, *map(float, b.pose)]]
    r = b.cuadro()
    assert "PERSONA_PERDIDA" not in r.eventos and b.s.presencia == Seguidor.VISTA
    b.correr(0.6, None)
    assert b.fsm.estado == Estado.LOST


def test_repite_el_evento_si_la_fsm_no_concuerda():
    b = Banco()
    b.correr(2.0, (1.2, 0.0))
    b.persona = None
    b.fsm.paso(DT, [Evento(Tipo.ENLACE_CAIDO)])     # congelada: ignora la pérdida
    b.correr(1.0)
    assert b.fsm.estado == Estado.FOLLOW
    b.fsm.paso(DT, [Evento(Tipo.ENLACE_OK)])
    b.correr(0.4)
    assert b.fsm.estado == Estado.LOST


@pytest.mark.parametrize("caso", ["sin_estado", "estado_viejo", "congelada", "otro_estado"])
def test_sin_estado_fiable_el_cmd_es_cero(caso):
    b = Banco()
    b.correr(2.0, (1.5, 0.3))
    assert b.salidas[-1].vx > 0
    if caso == "sin_estado":
        r = b.s.procesar(b.t + 40 * MS, b.medida(), None)
    else:
        if caso == "estado_viejo":
            b.edad_estado = 0.8
        elif caso == "congelada":
            b.fsm.congelado = True
        else:
            b.fsm.estado = Estado.SIGNAL
        r = b.cuadro()
    assert (r.vx, r.w) == (0.0, 0.0)


def test_cuadros_de_otra_camara_no_cuentan_como_ausencia():
    b = Banco()
    b.correr(2.0, (1.2, 0.0))
    b.persona = None
    for _ in range(50):
        b.cuadro(hay_imagen=False)
    assert b.s.presencia == Seguidor.VISTA


def test_sin_odometria_reciente_no_se_mueve():
    b = Banco()
    b.correr(2.0, (1.5, 0.0))
    viejo = b.estado()
    r = b.s.procesar(b.t + S, b.medida(), viejo, 0.0)
    assert (r.vx, r.w) == (0.0, 0.0)


def test_reinicio_de_la_odometria_olvida_a_la_persona():
    b = Banco()
    b.correr(2.0, (1.2, 0.0))
    b.pose[:] = (2.0, 2.0, 1.0)
    r = b.cuadro()
    assert b.s.presencia == Seguidor.NUNCA and (r.vx, r.w) == (0.0, 0.0)
