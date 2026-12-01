"""NavegacionSocial paso 1: grilla LiDAR, corredor y bloqueo dinámico, con barridos sintéticos."""
import dataclasses
import math

import pytest
from dataclasses import replace

from robot_core.core.estado import Esquinas, Estado, EstadoGlobal, InfoFsm, Modo, Persona, Pose
from robot_core.core.eventos import Tipo
from robot_core.core.fsm import FSM
from robot_core.core.navegacion import Barrido, crear_navegacion
from robot_core.core.navegacion_social import NavegacionSocial

DT = 0.05
N = 450
INC = 2 * math.pi / N
LASER_X = 0.089


def barrido(t, objetos=(), muro=None):
    """Barrido con el marco del LD19 (x 0.089, yaw -90°). `objetos`: círculos (x, y, r) en base_link
    con el robot en el origen; `muro`: x de una pared frontal (opcional)."""
    rangos = []
    for i in range(N):
        ang = -math.pi + i * INC - math.pi / 2          # dirección en base_link
        dx, dy = math.cos(ang), math.sin(ang)
        mejor = math.inf
        for ox, oy, r in objetos:
            fx, fy = ox - LASER_X, oy
            b = fx * dx + fy * dy
            disc = b * b - (fx * fx + fy * fy - r * r)
            if disc >= 0 and b - math.sqrt(disc) > 0:
                mejor = min(mejor, b - math.sqrt(disc))
        if muro is not None and dx > 1e-6:
            mejor = min(mejor, (muro - LASER_X) / dx)
        rangos.append(mejor if mejor < 8.0 else math.inf)
    return Barrido(t, -math.pi, INC, 0.05, 12.0, rangos)


class Banco:
    """Robot quieto en el origen; reloj propio y FSM real para ver las transiciones."""

    def __init__(self, estado=Estado.FOLLOW, persona=None, objetos=(), muro=None):
        self.nav = NavegacionSocial()
        self.fsm = FSM(estado)
        self.t = 10_000_000_000
        self.objetos, self.muro, self.persona = list(objetos), muro, persona
        self.eventos, self.modos = [], []
        self.esquinas = Esquinas()

    def paso(self, scan_viejo=False):
        self.t += int(DT * 1e9)
        if self.t % int(0.1e9) < int(DT * 1e9):          # LD19 a 10 Hz
            self.scan = barrido(self.t - (10**9 if scan_viejo else 0), self.objetos, self.muro)
        odom = Pose(self.t, 0.0, 0.0, 0.0)
        est = EstadoGlobal(t_ns=self.t, fsm=self.fsm.info(), persona=self.persona, esquinas=self.esquinas, odom=odom)
        s = self.nav.tick(getattr(self, "scan", None), None, odom, est)
        self.modos.append(s.modo)
        self.eventos += [(round((self.t - 10_000_000_000) / 1e9, 2), e) for e in s.eventos]
        self.fsm.paso(DT, s.eventos)
        return s

    def correr(self, seg, **kw):
        for _ in range(round(seg / DT)):
            s = self.paso(**kw)
        return s

    def tipos(self):
        return [e.tipo for _, e in self.eventos]


def test_crear_navegacion_devuelve_la_social_que_hereda_la_esquina():
    from robot_core.core.maniobra import NavegacionEsquina
    n = crear_navegacion()
    assert isinstance(n, NavegacionSocial) and isinstance(n, NavegacionEsquina)


def test_sin_obstaculos_no_bloquea():
    b = Banco()
    s = b.correr(3.0)
    assert b.eventos == [] and s.modo == Modo.PASS


def test_celdas_nuevas_directamente_en_el_corredor_son_dinamicas():
    b = Banco(muro=0.9)
    b.correr(2.0)                                  # muro estático a 0.9 m, fuera del corredor (0.76)
    assert b.eventos == []
    b.muro = 0.7                                   # se acerca: celdas nuevas dentro del corredor
    b.correr(0.3)
    assert b.fsm.estado == Estado.BLOQUEADO_DINAMICO


def test_estatico_visto_desde_lejos_que_entra_al_corredor_no_bloquea():
    # Estática por tener >= 1 s fuera del corredor; luego el corredor la alcanza (robot gira hacia ella).
    b = Banco(muro=1.2)
    b.correr(1.5)
    assert all(o[1] == "estatica" for o in b.nav._ocup.values())
    b.nav.g = replace(b.nav.g, largo=1.4)          # el corredor la alcanza
    b.correr(1.0)
    assert b.eventos == [] and b.fsm.estado == Estado.FOLLOW


def test_objeto_que_aparece_en_el_corredor_bloquea_y_pide_stop():
    b = Banco()
    b.correr(1.5)
    b.objetos = [(0.5, 0.0, 0.12)]
    s = b.correr(0.2)
    assert Tipo.OBSTACULO_DINAMICO in b.tipos()
    assert b.fsm.estado == Estado.BLOQUEADO_DINAMICO
    assert s.modo == Modo.STOP and s.cmd == (0.0, 0.0)


def test_se_va_a_los_3_s_y_libera_tras_0_5_s_libre():
    b = Banco()
    b.correr(1.5)
    b.objetos = [(0.5, 0.0, 0.12)]
    b.correr(0.2)
    b.correr(3.0)
    assert b.fsm.estado == Estado.BLOQUEADO_DINAMICO
    t0 = b.t
    b.objetos = []
    b.correr(1.0)
    libre = [(t, e) for t, e in b.eventos if e.tipo == Tipo.OBSTACULO_LIBRE]
    assert len(libre) == 1 and libre[0][1].datos == {"motivo": "libre"}
    assert 0.45 <= libre[0][0] - (t0 - 10_000_000_000) / 1e9 <= 0.8
    assert b.fsm.estado == Estado.FOLLOW


def test_se_queda_9_s_libera_como_estatico_a_los_8_s_y_no_rebloquea():
    b = Banco()
    b.correr(1.5)
    b.objetos = [(0.5, 0.0, 0.12)]
    b.correr(0.1)
    t_bloq = b.t
    b.correr(9.0)
    libre = [(t, e) for t, e in b.eventos if e.tipo == Tipo.OBSTACULO_LIBRE]
    assert len(libre) == 1 and libre[0][1].datos == {"motivo": "estatico"}
    assert abs((libre[0][0] * 1e9 + 10_000_000_000 - t_bloq) / 1e9 - 8.0) < 0.2
    assert b.fsm.estado == Estado.FOLLOW
    assert b.tipos().count(Tipo.OBSTACULO_DINAMICO) == 1
    assert b.modos[-1] == Modo.PASS


def test_relevo_de_personas_no_reinicia_el_temporizador():
    b = Banco()
    b.correr(1.5)
    b.objetos = [(0.5, 0.0, 0.12)]
    b.correr(0.1)
    t_bloq = b.t
    for _ in range(3):                              # cada 2 s sale uno y entra otro, sin hueco
        b.correr(2.0)
        b.objetos = [(0.45, 0.05, 0.12)] if b.objetos[0][0] == 0.5 else [(0.5, 0.0, 0.12)]
    b.correr(2.5)
    libre = [(t, e) for t, e in b.eventos if e.tipo == Tipo.OBSTACULO_LIBRE]
    assert libre and libre[0][1].datos["motivo"] == "estatico"
    assert abs((libre[0][0] * 1e9 + 10_000_000_000 - t_bloq) / 1e9 - 8.0) < 0.2


def test_persona_seguida_dentro_del_corredor_no_bloquea():
    persona = Persona(0.6, 0.0, 0.0, 0.0, 0.0, "persona_espalda", False)
    b = Banco(persona=persona)
    b.correr(1.5)
    b.objetos = [(0.6, 0.0, 0.2)]
    b.correr(3.0)
    assert b.eventos == [] and b.fsm.estado == Estado.FOLLOW


def test_persona_vieja_no_se_excluye():
    persona = Persona(0.6, 0.0, 0.0, 0.0, 2.0, "persona_espalda", True)
    b = Banco(persona=persona)
    b.correr(1.5)
    b.objetos = [(0.6, 0.0, 0.2)]
    b.correr(0.3)
    assert Tipo.OBSTACULO_DINAMICO in b.tipos()


def test_corredor_en_follow_apunta_a_la_persona():
    persona = Persona(2.0, 2.0, 0.0, 0.0, 0.0, "persona_espalda", False)     # a 45° a la izquierda
    b = Banco(persona=persona)
    b.correr(1.0)
    b.objetos = [(0.5, 0.5, 0.06)]               # dentro del corredor girado, fuera del recto
    b.correr(0.2)
    assert Tipo.OBSTACULO_DINAMICO in b.tipos()
    b2 = Banco()
    b2.correr(1.0)
    b2.objetos = [(0.5, 0.5, 0.06)]
    b2.correr(0.5)
    assert b2.eventos == []


def test_estados_sin_movimiento_no_bloquean():
    for estado in (Estado.LOST, Estado.TURN_AROUND, Estado.SIGNAL, Estado.WAIT_PERSON):
        b = Banco(estado)
        b.correr(1.0)
        b.objetos = [(0.5, 0.0, 0.12)]
        b.correr(1.0)
        assert Tipo.OBSTACULO_DINAMICO not in b.tipos() and b.fsm.estado == estado


def test_scan_viejo_no_emite_eventos_ni_cambia_la_salida():
    b = Banco()
    b.correr(1.0)
    b.objetos = [(0.5, 0.0, 0.12)]
    s = b.correr(1.0, scan_viejo=True)
    assert b.eventos == [] and s.modo == Modo.PASS


def test_scan_viejo_en_bloqueo_mantiene_stop():
    b = Banco()
    b.correr(1.0)
    b.objetos = [(0.5, 0.0, 0.12)]
    b.correr(0.2)
    b.objetos = []
    s = b.correr(1.0, scan_viejo=True)
    assert b.fsm.estado == Estado.BLOQUEADO_DINAMICO and s.modo == Modo.STOP


def test_maniobra_heredada_approach_sigue_andando():
    from robot_core.core.estado import Esquinas
    n = NavegacionSocial()
    odom = Pose(10**10, 0.0, 0.0, 0.0)
    est = EstadoGlobal(t_ns=10**10, fsm=InfoFsm(Estado.APPROACH, t_en_estado=6.0),
                       esquinas=Esquinas(lejana=(2.0, 0.0), ultima="esquina_lejana"), odom=odom)
    s = n.tick(barrido(10**10), None, odom, est)
    assert s.cmd is not None and s.cmd[0] > 0 and s.modo == Modo.PASS


# --- evasión VFH (FOLLOW, APPROACH) --------------------------------------------------------------------------
def _persona(x=2.0, y=0.0, edad=0.0):
    return Persona(x, y, 0.0, 0.0, edad, "persona_espalda", False)


def test_follow_con_estatico_en_el_corredor_hace_override_con_vfh_y_vuelve_a_pass():
    b = Banco(persona=_persona(), objetos=[(0.55, 0.0, 0.15)])
    b.correr(9.5)                                            # bloquea, a los 8 s pasa a estático y sigue
    assert b.fsm.estado == Estado.FOLLOW
    s = b.correr(0.3)
    assert s.modo == Modo.OVERRIDE and s.cmd[1] != 0.0 and 0.0 <= s.cmd[0] <= 0.12
    b.objetos = []                                           # el obstáculo desaparece
    b.correr(0.3)
    assert b.modos[-1] == Modo.OVERRIDE                      # histéresis: aún no vuelve a PASS
    assert b.correr(1.0).modo == Modo.PASS


def test_follow_sin_persona_fresca_no_hace_override():
    b = Banco(persona=_persona(edad=2.0), objetos=[(0.55, 0.0, 0.15)])
    b.correr(12.0)
    assert Modo.OVERRIDE not in b.modos


def test_follow_sin_hueco_para_vfh_hace_stop_y_la_fsm_sigue_en_follow():
    anillo = [(0.45 * math.cos(a), 0.45 * math.sin(a), 0.12) for a in (i * math.pi / 6 for i in range(12))]
    b = Banco(persona=_persona(), objetos=anillo)
    b.correr(10.0)
    s = b.correr(0.2)
    assert s.modo == Modo.STOP and s.cmd == (0.0, 0.0) and b.fsm.estado == Estado.FOLLOW


# --- GUIDE: ruta de maniobra + VFH solo con estáticas, y DONE ----------------------------------------
def _guia(ruta_x=3.0, plan=True, **kw):
    """GUIDE con el robot en el origen y la ruta de vuelta (ruta[0] es el inicio) recta hacia +x.
    plan=False: la vuelta sin mapa (ruta al revés + VFH), que queda de respaldo si no hay camino."""
    b = Banco(Estado.GUIDE, **kw)
    b.nav.g = dataclasses.replace(b.nav.g, plan_en_guia=plan)
    b.nav.ruta = [(ruta_x - 0.2 * k, 0.0) for k in range(round(ruta_x / 0.2) + 1)]
    return b


def test_guide_con_plan_sin_estaticos_avanza_por_la_ruta():
    b = _guia()
    s = b.correr(1.0)
    assert s.modo == Modo.PASS and s.cmd[0] > 0.0 and abs(s.cmd[1]) < 0.2
    assert b.nav.plan and not b.nav._evadiendo


def test_guide_con_plan_rodea_el_estatico_sin_vfh():
    b = _guia(objetos=[(0.55, 0.0, 0.15)])
    b.correr(9.5)                                            # bloquea, a los 8 s pasa a estático y sigue
    assert b.fsm.estado == Estado.GUIDE
    s = b.correr(1.0)
    assert not b.nav._evadiendo and s.cmd[1] != 0.0          # gira hacia el rodeo planeado, sin VFH
    assert min(math.hypot(x - 0.55, y) for x, y in b.nav.plan) > 0.15 + b.nav.mapa.p.radio - 0.05


def test_guide_con_plan_en_hilo_espera_quieto_y_luego_avanza():
    """En la Pi el plan se calcula en otro hilo: mientras llega el primero, el robot espera quieto."""
    b = _guia()
    b.nav.g = dataclasses.replace(b.nav.g, plan_en_hilo=True)
    b.correr(0.05)                                           # primer tick: la maniobra fija el punto `_mira`
    s = b.correr(0.05)
    assert b.nav.plan or s.cmd == (0.0, 0.0)
    b.nav._hilo_plan.join(2.0)
    s = b.correr(0.5)
    assert b.nav.plan and s.modo == Modo.PASS and s.cmd[0] > 0.0 and not b.nav._evadiendo


@pytest.mark.parametrize("hilo", [False, True])
def test_guide_sin_camino_sigue_con_la_vuelta_de_antes(monkeypatch, hilo):
    """Prueba real del 1 dic: el plan no encontró camino y la vuelta de respaldo fallaba en cada tick
    (`_i` None): el robot quedó quieto con la persona detrás."""
    import robot_core.core.navegacion_social as ns
    monkeypatch.setattr(ns, "planear", lambda *a, **k: None)
    b = _guia()
    b.nav.g = dataclasses.replace(b.nav.g, plan_en_hilo=hilo)
    for _ in range(40):                                      # 2 s, varios replaneos
        s = b.correr(0.05)
        if b.nav._hilo_plan is not None:
            b.nav._hilo_plan.join(1.0)
    assert b.nav._sin_camino                                 # y ningún tick lanzó error
    assert s.cmd[0] > 0.0                                    # sigue avanzando por la ruta


def test_guide_sin_estaticos_usa_el_cmd_de_la_ruta():
    b = _guia(plan=False)
    s = b.correr(1.0)
    assert s.modo == Modo.PASS and s.cmd[0] > 0.0 and abs(s.cmd[1]) < 1e-6
    assert b.nav._mira is not None and not b.nav._evadiendo


def test_guide_con_estatico_en_la_ruta_usa_vfh_y_vuelve_al_cmd_de_la_ruta():
    b = _guia(plan=False, objetos=[(0.55, 0.0, 0.15)])
    b.correr(9.5)                                            # bloquea, a los 8 s pasa a estático y sigue
    assert b.fsm.estado == Estado.GUIDE
    s = b.correr(0.3)
    assert s.modo == Modo.PASS and s.cmd[1] != 0.0 and b.nav._evadiendo   # rodea: no es el cmd recto
    b.objetos = []
    b.correr(0.3)
    assert b.nav._evadiendo                                  # histéresis de 0.5 s
    s = b.correr(1.0)
    assert not b.nav._evadiendo and abs(s.cmd[1]) < 1e-6 and s.cmd[0] > 0.0


def test_guide_afinando_no_hace_vfh():
    b = _guia(ruta_x=0.8, objetos=[(0.55, 0.0, 0.15)])      # a menos de 1 m del inicio: afina
    b.correr(10.0)
    assert b.nav.afinando and not b.nav._evadiendo and b.fsm.estado == Estado.GUIDE


def test_guide_con_objeto_dinamico_bloquea_y_vuelve_sin_decir_sigueme():
    b = _guia()
    b.correr(1.0)
    b.objetos = [(0.5, 0.0, 0.12)]
    b.correr(0.5)
    assert b.fsm.estado == Estado.BLOQUEADO_DINAMICO and b.fsm.previo == Estado.GUIDE
    b.objetos = []
    assert b.correr(1.0).cmd[0] > 0.0 and b.fsm.estado == Estado.GUIDE


def test_done_para():
    b = Banco(Estado.DONE)
    s = b.correr(0.5)
    assert s.modo == Modo.STOP and s.cmd == (0.0, 0.0)
