"""Núcleo completo sin E/S: enlace caído, descartes, navegación y robot sin PC."""
import subprocess
import sys
from pathlib import Path

import pytest

from robot_core import protocolo as pr
from robot_core.core.estado import Estado, Modo, Persona, Pose
from robot_core.core.eventos import Evento, Tipo
from robot_core.core.navegacion import Navegacion, SalidaNavegacion
from robot_core.core.nucleo import CmdSeguimiento, Nucleo

MS = 1_000_000


class Banco:
    """Núcleo a 20 Hz con odometría; `pc` = (vx, w) que manda el PC en cada tick (o None)."""

    def __init__(self, nucleo=None):
        self.n = nucleo or Nucleo()
        self.t = 1_000_000_000
        self.voces = []
        self.salida = None

    def correr(self, segundos, pc=None, eventos=()):
        for _ in range(round(segundos * 20)):
            self.t += 50 * MS
            self.n.recibir_odom(Pose(self.t, 0.0, 0.0, 0.0))
            if pc is not None:
                self.n.recibir_cmd(CmdSeguimiento(*pc, self.t - 60 * MS), self.t)
            for e in eventos:
                self.n.recibir_evento(Evento(e), self.t - 60 * MS, self.t)
            s = self.n.tick(self.t)
            self.voces += s.voces
            self.salida = s.estado
        return self.salida


def test_sin_pc_el_cmd_es_cero_y_no_hay_voz():
    b = Banco()
    e = b.correr(10.0)
    assert (e.cmd_final.vx, e.cmd_final.w) == (0, 0) and b.voces == [] and not e.fsm.congelado


def test_pc_vivo_mueve():
    e = Banco().correr(0.5, pc=(0.1, 0.3))
    assert (e.cmd_final.vx, e.cmd_final.w, e.cmd_final.origen) == (0.1, 0.3, "SEGUIMIENTO")
    assert e.salud.latencia_ms == pytest.approx(60)


def test_corte_corto_para_a_los_300_ms_sin_voz():
    b = Banco()
    b.correr(0.5, pc=(0.1, 0.0))
    assert b.correr(0.25).cmd_final.vx == 0.1
    assert b.correr(0.1).cmd_final.vx == 0.0
    b.correr(0.65)                                  # 1 s en total
    assert b.voces == [] and not b.salida.fsm.congelado
    assert b.correr(0.1, pc=(0.1, 0.0)).cmd_final.vx == 0.1


def test_corte_largo_congela_y_retoma():
    b = Banco()
    b.correr(0.5, pc=(0.1, 0.0))
    b.correr(0.1, pc=(0.1, 0.0), eventos=[Tipo.PERSONA_PERDIDA])
    b.correr(0.5, pc=(0.0, 0.0))
    t_antes = b.salida.fsm.t_en_estado
    e = b.correr(1.9)
    assert not e.fsm.congelado
    b.voces.clear()
    e = b.correr(3.1)                               # 5 s de corte
    assert e.fsm.congelado and e.salud.enlace_caido and e.fsm.estado == Estado.LOST
    assert b.voces == ["sin_conexion"]
    assert t_antes + 1.9 < e.fsm.t_en_estado < t_antes + 2.1     # congelado a los 2 s
    e = b.correr(0.1, pc=(0.0, 0.2))
    assert not e.fsm.congelado and e.fsm.estado == Estado.LOST and e.cmd_final.w == 0.2


def test_cmd_viejo_o_del_futuro_se_descarta():
    b = Banco()
    b.correr(0.1)
    assert not b.n.recibir_cmd(CmdSeguimiento(0.1, 0, b.t - 600 * MS), b.t)
    assert not b.n.recibir_cmd(CmdSeguimiento(0.1, 0, b.t + 60 * MS), b.t)
    assert b.correr(0.05).cmd_final.vx == 0 and b.n.descartados == 2


def test_cmd_atascados_no_reviven_el_enlace():
    b = Banco()
    b.correr(0.5, pc=(0.1, 0.0))
    b.correr(3.0)
    b.n.recibir_cmd(CmdSeguimiento(0.1, 0, b.t - 2500 * MS), b.t)
    e = b.correr(0.05)
    assert e.fsm.congelado and e.cmd_final.vx == 0


def test_eventos_viejos_o_ajenos_se_descartan():
    b = Banco()
    b.correr(0.1, pc=(0, 0))
    assert not b.n.recibir_evento(Evento(Tipo.PERSONA_PERDIDA), b.t - 2000 * MS, b.t)
    assert not b.n.recibir_evento(Evento(Tipo.ENLACE_OK), b.t, b.t)
    assert not b.n.recibir_evento(Evento(Tipo.OBSTACULO_DINAMICO), b.t, b.t)
    assert b.correr(0.1, pc=(0, 0)).fsm.estado == Estado.FOLLOW


def test_persona_envejece_y_historial_de_1_s():
    b = Banco()
    b.correr(3.0)
    h = b.n.historial_odom()
    assert 1.1e9 <= h[-1].t_ns - h[0].t_ns <= 1.2e9
    b.n.recibir_cmd(CmdSeguimiento(0, 0, b.t, Persona(1, 0, 0, 0, 0.0, "persona_espalda", False)), b.t)
    e = b.correr(1.0)
    assert e.persona.edad == pytest.approx(1.0) and e.persona.predicha


class NavFija(Navegacion):
    def __init__(self, salida):
        self.salida, self.vistos = salida, []

    def tick(self, scan, prof, odom, estado):
        self.vistos.append((odom, estado))
        if self.salida is None:
            raise RuntimeError("fallo")
        return self.salida


def test_navegacion_reemplazable_manda_y_ve_el_estado():
    nav = NavFija(SalidaNavegacion(Modo.OVERRIDE, cmd=(0.05, 0.4)))
    e = Banco(Nucleo(nav)).correr(0.3, pc=(0.1, 0.0))
    assert (e.cmd_final.vx, e.cmd_final.w, e.seguridad.modo) == (0.05, 0.4, Modo.OVERRIDE)
    assert nav.vistos[-1][0] is not None and nav.vistos[-1][1].fsm.estado == Estado.FOLLOW


def test_navegacion_que_falla_detiene_a_los_300_ms():
    nav = NavFija(SalidaNavegacion())
    b = Banco(Nucleo(nav))
    b.correr(0.3, pc=(0.1, 0.0))
    nav.salida = None
    assert b.correr(0.25, pc=(0.1, 0.0)).cmd_final.vx == 0.1
    e = b.correr(0.15, pc=(0.1, 0.0))
    assert (e.cmd_final.vx, e.cmd_final.origen) == (0.0, "navegacion_muda")


def test_eventos_de_navegacion_llegan_a_la_fsm():
    nav = NavFija(SalidaNavegacion(eventos=[Evento(Tipo.ESQUINA_LIDAR, {"x": 4.0, "y": 0.0})]))
    e = Banco(Nucleo(nav)).correr(0.05, pc=(0.1, 0.0), eventos=[Tipo.PERSONA_PERDIDA])
    assert e.fsm.estado == Estado.APPROACH and e.esquinas.lejana == (4.0, 0.0) and e.cmd_final.vx == 0


def test_valores_raros_no_rompen_el_state():
    nav = NavFija(SalidaNavegacion(Modo.LIMIT, v_max=float("inf"),
                                   eventos=[Evento(Tipo.ESQUINA_LIDAR, {"x": float("nan"), "y": 0})]))
    n = Nucleo(nav)
    e = Banco(n).correr(0.1, pc=(0.1, 0.0))
    assert e.seguridad.v_max is None and e.cmd_final.vx == 0 and e.esquinas.lejana is None
    pr.pack_state(e, n.historial_odom(), 1)


def test_core_no_importa_ros():
    codigo = ("import sys, robot_core.core.nucleo, robot_core.app; "
              "assert not [m for m in sys.modules if m.split('.')[0] in ('rclpy', 'numpy')]")
    raiz = Path(__file__).resolve().parents[2]
    subprocess.run([sys.executable, "-c", codigo], cwd=raiz, check=True)
