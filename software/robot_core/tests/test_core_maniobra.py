"""Maniobra de la esquina con el núcleo completo y un robot uniciclo (sin E/S)."""
import math

import pytest

from robot_core.core.estado import Estado, EstadoGlobal, InfoFsm, Pose
from robot_core.core.eventos import Evento, Tipo
from robot_core.core.maniobra import NavegacionEsquina
from robot_core.core.nucleo import CmdSeguimiento, Nucleo

DT = 0.05
MS = 1_000_000


class Banco:
    """El PC manda cmd (0, 0) y avisa la esquina mientras la FSM sigue o se acerca."""

    def __init__(self, esquina=(1.5, 0.0), rol="esquina_lejana", yaw=0.0):
        self.n = Nucleo()
        self.t = 1_000_000_000
        self.x, self.y, self.yaw = 0.0, 0.0, yaw
        self.esquina, self.rol = esquina, rol
        self.voces, self.historia = [], []
        self.pc_vivo = True
        self.detras = False

    def paso(self):
        self.t += 50 * MS
        self.n.recibir_odom(Pose(self.t, self.x, self.y, math.atan2(math.sin(self.yaw), math.cos(self.yaw))))
        estado = self.n.estado.fsm.estado
        if self.pc_vivo:
            self.n.recibir_cmd(CmdSeguimiento(0.0, 0.0, self.t - 60 * MS), self.t)
            eventos = []
            if estado in (Estado.FOLLOW, Estado.APPROACH):
                eventos.append(Evento(Tipo.ESQUINA_VISTA, {"rol": self.rol, "x": self.esquina[0],
                                                           "y": self.esquina[1]}))
            if self.detras:
                eventos.append(Evento(Tipo.PERSONA_DETRAS))
            for e in eventos:
                self.n.recibir_evento(e, self.t - 60 * MS, self.t)
        s = self.n.tick(self.t)
        self.voces += s.voces
        v, w = s.estado.cmd_final.vx, s.estado.cmd_final.w
        self.yaw += w * DT
        self.x += v * DT * math.cos(self.yaw)
        self.y += v * DT * math.sin(self.yaw)
        self.historia.append((s.estado.fsm.estado, v, w, self.x, self.y, self.yaw))
        return s.estado

    def hasta(self, estado, limite=60.0):
        for _ in range(round(limite / DT)):
            e = self.paso()
            if e.fsm.estado == estado:
                return e
        raise AssertionError(f"no llegó a {estado}: está en {e.fsm.estado}, cmd={e.cmd_final}")

    def distancia(self):
        return math.hypot(self.esquina[0] - self.x, self.esquina[1] - self.y)

    def rumbo_a_la_esquina(self):
        a = math.atan2(self.esquina[1] - self.y, self.esquina[0] - self.x) - self.yaw
        return math.atan2(math.sin(a), math.cos(a))


@pytest.mark.parametrize("esquina,rol,yaw", [((1.7, 0.0), "esquina_lejana", 0.0),
                                             ((1.2, 0.8), "esquina_inicio", 0.0),
                                             ((-0.9, -1.1), "esquina_lejana", 3.0)])
def test_va_a_la_esquina_avisa_gira_avanza_y_espera(esquina, rol, yaw):
    b = Banco(esquina, rol, yaw)
    b.hasta(Estado.APPROACH, 1.0)
    for _ in range(round(4.8 / DT)):                       # deja tiempo para quitarse
        b.paso()
    assert (b.x, b.y, b.yaw) == (0.0, 0.0, yaw)
    b.hasta(Estado.SIGNAL)
    assert b.distancia() == pytest.approx(0.5, abs=0.04) and abs(b.rumbo_a_la_esquina()) < 0.16
    llegada = (b.x, b.y, b.yaw)
    b.hasta(Estado.TURN_AROUND, 4.0)
    assert (b.x, b.y, b.yaw) == llegada                    # en SIGNAL no se mueve
    b.hasta(Estado.WAIT_PERSON)
    assert b.yaw - llegada[2] == pytest.approx(math.pi, abs=0.1)
    assert math.hypot(b.x - llegada[0], b.y - llegada[1]) == pytest.approx(0.5, abs=0.04)
    assert b.distancia() == pytest.approx(1.0, abs=0.08)   # se alejó de la esquina
    quieta = (b.x, b.y, b.yaw)
    for _ in range(round(8.0 / DT)):
        b.paso()
    b.detras = True
    b.hasta(Estado.GUIDE, 1.0)
    for _ in range(round(3.0 / DT)):
        b.paso()
    assert (b.x, b.y, b.yaw) == quieta                     # sin ruta guardada (nunca hubo persona): quieto
    assert b.voces == ["apartate", "esquina", "ponte_detras", "ponte_detras", "sigueme"]
    v = [h[1] for h in b.historia]
    w = [abs(h[2]) for h in b.historia]
    assert max(v) <= 0.12 and min(v) >= 0 and max(w) <= 0.5


def test_si_ya_esta_mas_cerca_solo_la_mira_y_no_retrocede():
    b = Banco((0.4, 0.2))
    b.hasta(Estado.SIGNAL)
    assert all(h[1] == 0 for h in b.historia) and abs(b.rumbo_a_la_esquina()) < 0.16


def test_corte_del_enlace_para_la_maniobra_y_la_retoma():
    b = Banco((1.7, 0.0))
    b.hasta(Estado.APPROACH, 1.0)
    for _ in range(round(8.0 / DT)):
        b.paso()
    assert b.x > 0.1
    b.pc_vivo = False
    for _ in range(round(0.4 / DT)):
        b.paso()
    x = b.x
    for _ in range(round(4.0 / DT)):
        b.paso()
    assert b.x == x and b.n.estado.fsm.congelado
    b.pc_vivo = True
    b.hasta(Estado.WAIT_PERSON)
    assert "sin_conexion" in b.voces


def test_tras_un_bloqueo_approach_no_repite_la_espera_de_5_s():
    from robot_core.core.estado import EstadoGlobal, Esquinas, InfoFsm
    from robot_core.core.maniobra import NavegacionEsquina
    nav = NavegacionEsquina()
    pose = Pose(0, 0.0, 0.0, 0.0)
    esquinas = Esquinas(lejana=(3.0, 0.0), ultima="esquina_lejana")

    def tick(estado, previo, t_en):
        return nav.tick(None, None, pose, EstadoGlobal(fsm=InfoFsm(estado, previo, t_en), esquinas=esquinas))

    assert tick(Estado.APPROACH, Estado.FOLLOW, 3.0).cmd == (0.0, 0.0)          # esperando
    assert tick(Estado.APPROACH, Estado.FOLLOW, 5.1).cmd[0] > 0                 # ya avanza
    assert tick(Estado.BLOQUEADO_DINAMICO, Estado.APPROACH, 1.0).cmd == (0.0, 0.0)
    assert tick(Estado.APPROACH, Estado.BLOQUEADO_DINAMICO, 0.05).cmd[0] > 0    # vuelve sin esperar
    # un bloqueo durante la espera sí la repite
    nav2 = NavegacionEsquina()
    nav2.tick(None, None, pose, EstadoGlobal(fsm=InfoFsm(Estado.APPROACH, Estado.FOLLOW, 2.0), esquinas=esquinas))
    nav2.tick(None, None, pose, EstadoGlobal(fsm=InfoFsm(Estado.BLOQUEADO_DINAMICO, Estado.APPROACH, 0.1),
                                             esquinas=esquinas))
    s = nav2.tick(None, None, pose, EstadoGlobal(fsm=InfoFsm(Estado.APPROACH, Estado.BLOQUEADO_DINAMICO, 0.05),
                                                 esquinas=esquinas))
    assert s.cmd == (0.0, 0.0)


def test_la_ruta_borra_los_rodeos():
    nav = NavegacionEsquina()
    ida = [(0.1 * k, 0.0) for k in range(21)]
    rodeo = [(2.0, 0.1 * k) for k in range(1, 9)] + [(2.0 - 0.1 * k, 0.8) for k in range(1, 9)]
    cierre = [(1.2, 0.8 - 0.1 * k) for k in range(1, 9)]       # vuelve a (1.2, 0)
    sigue = [(1.2, -0.1 * k) for k in range(1, 9)]
    for x, y in ida + rodeo + cierre + sigue:
        nav._recordar(Pose(0, x, y, 0.0))
    assert nav.ruta[0] == (0.0, 0.0) and nav.ruta[-1] == pytest.approx((1.2, -0.8), abs=0.2)
    assert max(x for x, _ in nav.ruta) < 1.5 and max(y for _, y in nav.ruta) <= 0.0


def test_el_tag_de_llegada_no_termina_la_fase_1():
    nav = NavegacionEsquina()
    nav.ruta = [(0.0, 0.0)]
    cerca = Evento(Tipo.ESQUINA_VISTA, {"rol": "esquina_inicio", "x": -0.8, "y": 0.0})
    lejos = Evento(Tipo.ESQUINA_VISTA, {"rol": "esquina_lejana", "x": 5.0, "y": 1.0})
    for estado in (Estado.FOLLOW, Estado.LOST):
        g = EstadoGlobal(fsm=InfoFsm(estado))
        assert not nav.acepta(cerca, g) and nav.acepta(lejos, g)
    assert nav.acepta(cerca, EstadoGlobal(fsm=InfoFsm(Estado.GUIDE)))

