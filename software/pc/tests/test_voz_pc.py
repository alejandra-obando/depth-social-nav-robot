from protocolo import HEADER_LEN, unpack_state
from robot_core.app import Robot
from robot_core.core.estado import EstadoGlobal
from robot_core.core.nucleo import SalidaTick
from voz_pc import VozPC


class Altavoz:
    def __init__(self):
        self.dichas = []

    def decir(self, nombre):
        self.dichas.append(nombre)


class Servidor:
    def __init__(self):
        self.estados = []

    def recibidos(self):
        return []

    def publicar(self, mensaje):
        self.estados.append(unpack_state(mensaje[HEADER_LEN:]))


class Nucleo:
    """Dice lo que se le indique en cada tick."""

    def __init__(self, guion):
        self.guion = list(guion)

    def tick(self, t_ns):
        return SalidaTick(EstadoGlobal(t_ns=t_ns), self.guion.pop(0))

    def historial_odom(self):
        return []


def correr(guion):
    servidor = Servidor()
    robot = Robot(servidor, Altavoz(), nucleo=Nucleo(guion))
    for i in range(len(guion)):
        robot.paso(i * 50_000_000)
    return servidor.estados


def test_cada_frase_del_robot_suena_una_vez_en_el_pc():
    altavoz = Altavoz()
    voz = VozPC(altavoz)
    for estado in correr([[], ["guiame"], [], [], ["perdido"], [], ["perdido"], []]):
        voz.oir(estado)
    assert altavoz.dichas == ["guiame", "perdido", "perdido"]


def test_la_frase_no_se_pierde_si_se_pierde_su_state():
    altavoz = Altavoz()
    VozPC(altavoz).oir(correr([["esquina"], [], []])[-1])
    assert altavoz.dichas == ["esquina"]


def test_si_robot_core_se_reinicia_vuelve_a_hablar():
    altavoz = Altavoz()
    voz = VozPC(altavoz)
    for estado in correr([["guiame"], ["lejos"]]) + correr([[], ["guiame"]]):
        voz.oir(estado)
    assert altavoz.dichas == ["guiame", "lejos", "guiame"]
