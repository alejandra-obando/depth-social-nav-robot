"""Prueba integrada sin robot, todo por TCP real:

    simulador_streamer (tag dibujado) ──video──► seguir.EnVivo ◄──control──► robot_core simulado

El robot simulado mueve su odometría con el cmd que sale del árbitro, y la cámara dibuja a la
persona vista desde esa pose: lazo cerrado. Tarda unos 25 s.
"""
import socket
import threading
import time

import numpy as np
import pytest

import protocolo as p
import simulador_streamer as sim
from escena_sintetica import dibujar
from robot_core import protocolo as pr
from robot_core.adaptador_sim import BucleSimulado
from robot_core.app import Robot
from robot_core.core.estado import EstadoGlobal, Persona, Pose
from robot_core.core.estado import Estado
from robot_core.core.eventos import Tipo
from robot_core.servidor import ServidorControl
from seguimiento import Config
from seguir import EnVivo, reproducir


# ------------------------------------------------------------------ protocolos gemelos
def test_los_protocolos_gemelos_coinciden():
    for nombre in ("STATE", "CMD", "EVENT", "DEPTH", "CAM_SELECT", "PUERTO_CONTROL"):
        assert getattr(p, nombre) == getattr(pr, nombre)
    assert p.VERSION_CONTROL == pr.VERSION
    persona = {"x": 1.0, "y": 2.0, "vx": 0.1, "vy": 0.0, "edad": 0.2, "rol": "persona_espalda",
               "predicha": True}
    msg = p.pack_cmd(0.1, -0.2, 123, persona)
    assert p.unpack_header(msg)[0] == pr.CMD
    c = pr.unpack_cmd(msg[p.HEADER_LEN:])
    assert (c.vx, c.w, c.t_captura_ns, c.persona) == (0.1, -0.2, 123, Persona(**persona))
    msg = p.pack_event("ESQUINA_VISTA", 9, {"rol": "esquina_lejana", "x": 1, "y": 2})
    ev, t = pr.unpack_event(msg[p.HEADER_LEN:])
    assert ev.tipo == Tipo.ESQUINA_VISTA and t == 9 and ev.datos["x"] == 1
    msg = pr.pack_state(EstadoGlobal(t_ns=5, persona=Persona(**persona)), [Pose(4, 1.0, 2.0, 0.5)], 7)
    assert p.unpack_header(msg)[0] == p.STATE
    e = p.unpack_state(msg[p.HEADER_LEN:])
    assert (e["seq"], e["fsm"]["estado"], e["odom"], e["persona"]) == (7, "FOLLOW", [[4, 1.0, 2.0, 0.5]], persona)
    assert pr.pack_cam_select(3, 12, 25) == p.pack_cam_select(3, 12, 25)


@pytest.mark.parametrize("payload", [
    b"", b"[1]", b"{}", b'{"vx":"a","w":0,"t_captura_ns":1}', b'{"vx":NaN,"w":0,"t_captura_ns":1}',
    b'{"vx":0,"w":0,"t_captura_ns":1.5}', b'{"vx":0,"w":0,"t_captura_ns":1,"persona":3}', b"\xff"])
def test_cmd_invalido(payload):
    with pytest.raises(pr.ProtocoloError):
        pr.unpack_cmd(payload)


def test_evento_invalido():
    for payload in (b'{"evento":"NO","t_captura_ns":1}', b'{"evento":"PERSONA_VISTA"}'):
        with pytest.raises(pr.ProtocoloError):
            pr.unpack_event(payload)


# ------------------------------------------------------------------ lazo completo
class VozFalsa:
    def __init__(self):
        self.dichas = []

    def decir(self, nombre):
        self.dichas.append((time.monotonic(), nombre))

    def nombres(self):
        return [n for _, n in self.dichas]


class VideoSimulado:
    """El simulador_streamer en un hilo, con un interruptor para cortar la 'red'."""

    def __init__(self, escena):
        self.escena = escena
        self.cortado = False
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(4)
        self.puerto = self.srv.getsockname()[1]
        threading.Thread(target=self._aceptar, daemon=True).start()

    def _fuente(self):
        for cuadro in sim.fuente_sintetica(self.escena, 25.0, 50):
            while self.cortado:
                time.sleep(0.02)
            yield cuadro

    def _aceptar(self):
        while True:
            try:
                cli, _ = self.srv.accept()
            except OSError:
                return
            threading.Thread(target=sim.atender, args=(cli, self._fuente()), daemon=True).start()


class Mundo:
    def __init__(self, grabar):
        self.persona = None
        self.voz = VozFalsa()
        self.robot = Robot(ServidorControl(0, "127.0.0.1"), self.voz)
        self.bucle = BucleSimulado(self.robot)
        self.video = VideoSimulado(lambda: dibujar(self.persona and self.persona(), self.bucle.pose()))
        self.pc = EnVivo("127.0.0.1", Config(), self.video.puerto, self.robot.servidor.puerto, grabar,
                         callado=True)
        self.parar = threading.Event()
        self.cortado = False
        self.hilos = [threading.Thread(target=self.bucle.correr, daemon=True),
                      threading.Thread(target=self._pc, daemon=True)]

    def _pc(self):
        self.pc.iniciar()
        while not self.parar.is_set():
            if self.cortado:                # sin red: el PC no recibe video ni manda nada
                time.sleep(0.02)
            else:
                self.pc.paso(0.05)

    def cortar_red(self, cortar):
        self.cortado = self.video.cortado = cortar

    @property
    def estado(self):
        return self.robot.nucleo.estado

    def esperar(self, condicion, limite, que):
        fin = time.monotonic() + limite
        while time.monotonic() < fin:
            if condicion():
                return
            time.sleep(0.02)
        e = self.estado
        pytest.fail(f"no ocurrio en {limite} s: {que} (FSM {e.fsm.estado.value}, cmd {e.cmd_final})")

    def distancia(self):
        x, y, _ = self.bucle.pose()
        return float(np.hypot(self.persona()[0] - x, self.persona()[1] - y))

    def __enter__(self):
        for h in self.hilos:
            h.start()
        return self

    def __exit__(self, *_):
        self.parar.set()
        self.hilos[1].join(timeout=3)
        self.pc.cerrar()
        self.bucle.parar()
        self.hilos[0].join(timeout=3)
        self.robot.cerrar()
        self.video.srv.close()


def test_lazo_completo(tmp_path):
    grabacion = str(tmp_path / "grab")
    with Mundo(grabacion) as m:
        # Sin persona: enlace vivo y cmd (0, 0).
        m.esperar(lambda: m.estado.cmd_final.origen == "SEGUIMIENTO", 8, "enlace PC-robot")
        time.sleep(1.5)
        assert m.estado.cmd_final.vx == 0 and m.estado.cmd_final.w == 0 and m.bucle.pose() == (0, 0, 0)
        assert m.voz.nombres() == []

        # Persona que camina a 0.12 m/s: el robot la sigue.
        t0 = time.monotonic()
        m.persona = lambda: (1.1 + 0.12 * min(time.monotonic() - t0, 6.0), 0.15)   # empieza bajo 1.2 m: sin aviso
        m.esperar(lambda: m.estado.cmd_final.vx > 0.05, 4, "el robot avanza")
        time.sleep(6.0)
        assert m.estado.fsm.estado == Estado.FOLLOW and 0.8 < m.distancia() < 1.5
        assert m.estado.persona is not None and m.estado.persona.rol == "persona_espalda"
        assert m.voz.nombres() == ["guiame"]
        aqui = m.persona()

        # Oclusión corta.
        m.persona = None
        m.esperar(lambda: m.estado.fsm.estado == Estado.LOST, 2, "LOST")
        time.sleep(0.4)
        m.persona = lambda: aqui
        m.esperar(lambda: m.estado.fsm.estado == Estado.FOLLOW, 2, "recupera")
        assert m.voz.nombres() == ["guiame", "encontrado"]

        # Oclusión larga: voz y barrido sin avanzar.
        m.persona = None
        m.esperar(lambda: "perdido" in m.voz.nombres(), 4, "voz de búsqueda")
        time.sleep(0.8)
        assert m.estado.cmd_final.vx == 0 and abs(m.estado.cmd_final.w) > 0.2
        x, y, yaw = m.bucle.pose()
        frente = (x + 1.2 * np.cos(yaw), y + 1.2 * np.sin(yaw))
        m.persona = lambda: frente
        m.esperar(lambda: m.estado.fsm.estado == Estado.FOLLOW, 3, "recupera tras barrer")
        assert m.voz.nombres()[-1] == "encontrado"

        # Corte de red de 4 s.
        time.sleep(0.5)
        m.cortar_red(True)
        time.sleep(0.45)
        assert (m.estado.cmd_final.vx, m.estado.cmd_final.w) == (0, 0) and not m.estado.fsm.congelado
        m.esperar(lambda: "sin_conexion" in m.voz.nombres(), 2.5, "voz sin conexión")
        time.sleep(1.5)
        assert m.estado.fsm.congelado and m.estado.fsm.estado == Estado.FOLLOW
        m.cortar_red(False)
        m.esperar(lambda: not m.estado.fsm.congelado and m.estado.cmd_final.origen == "SEGUIMIENTO",
                  4, "retoma")
        time.sleep(1.0)
        assert m.estado.fsm.estado == Estado.FOLLOW and m.voz.nombres().count("sin_conexion") == 1

    # La grabación se repite sin robot y reproduce las pérdidas.
    decisiones = reproducir(grabacion, Config(), callado=True)
    eventos = [e for d in decisiones for e in d["eventos"]]
    assert len(decisiones) > 300
    assert eventos.count("PERSONA_PERDIDA") >= 2 and eventos.count("PERSONA_VISTA") >= 3
    assert max(d["vx"] for d in decisiones) > 0.05
