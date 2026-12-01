"""FSM por eventos con tabla de reglas (docs/arquitectura_v2.md §6).

Completos: la fase 1 (FOLLOW, LOST, APPROACH, SIGNAL), la vuelta (TURN_AROUND, WAIT_PERSON), la
fase 2 (GUIDE, DONE), BLOQUEADO_DINAMICO (espera a que se despeje el corredor y vuelve al estado
previo; mientras tanto ignora los eventos de seguimiento) y el congelado por ENLACE_CAIDO.
Los demás estados son STUBS declarados (APPROACH_BLOCKED): tienen autoridad y cámara pero no
comportamiento. Quien los implemente añade filas a REGLAS y TEMPORIZADORES.

Reglas de un tick:
  1. ENLACE_CAIDO congela: no avanza el tiempo, no hay temporizadores y se ignoran los demás
     eventos. ENLACE_OK descongela y se retoma donde estaba.
  2. Los eventos se procesan por prioridad (navegación antes que seguimiento) y hay como máximo
     UNA transición por tick: si navegación cambia el estado, gana.
  3. La voz la decide la FSM (reglas, temporizadores y entrada a estados).
"""
from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass

from .estado import Estado, InfoFsm
from .eventos import Evento, Tipo

T_BUSQUEDA = 1.5     # [s] en LOST antes de detenerse, hablar y barrer (§8)
T_REPETIR = 5.0      # [s] entre frases repetidas
T_SENAL = 3.0        # [s] que dura SIGNAL

STUBS = frozenset({Estado.APPROACH_BLOCKED})

# Destino especial de una regla o temporizador: regresar al estado desde el que se vino (`previo`).
VOLVER = "VOLVER"
T_PERMISO = 4.0      # [s] en BLOQUEADO_DINAMICO antes de repetir "permiso" (una sola vez)
T_BLOQUEO_MAX = 10.0  # [s] red de seguridad: navegación debería salir a los 8 s con OBSTACULO_LIBRE

# Cámaras por estado (§4): (máscara, fps D415, fps C270). bit0 = D415, bit1 = C270.
_D415 = (1, 25, 25)
_AMBAS = (3, 12, 12)
_C270 = (3, 3, 25)
CAMARA = {
    Estado.FOLLOW: _D415, Estado.LOST: _D415, Estado.APPROACH: _D415, Estado.APPROACH_BLOCKED: _D415,
    Estado.SIGNAL: _D415, Estado.BLOQUEADO_DINAMICO: _D415,
    Estado.TURN_AROUND: _AMBAS,
    Estado.GUIDE: _C270, Estado.WAIT_PERSON: _C270, Estado.DONE: _C270,
}
# GUIDE cerca del inicio (navegacion.afinando): la D415 sube para ver el tag de llegada.
CAMARA_AJUSTE = _AMBAS


@dataclass(frozen=True)
class Regla:
    origen: Estado
    evento: Tipo
    destino: Estado | str | None = None     # VOLVER: al estado previo; None: no cambia de estado, solo la voz
    voz: str | None = None
    si: Callable[[Evento], bool] | None = None
    pausa_voz: float = 0.0            # [s] mínimos antes de repetir la voz de esta regla
    una_vez: bool = False             # la regla solo actúa la primera vez


@dataclass(frozen=True)
class Temporizador:
    estado: Estado
    tras: float                       # [s] desde la entrada al estado
    cada: float | None = None         # None: una sola vez
    voz: str | None = None
    destino: Estado | str | None = None


REGLAS = (
    # FOLLOW
    Regla(Estado.FOLLOW, Tipo.PERSONA_VISTA, voz="guiame", una_vez=True),
    Regla(Estado.FOLLOW, Tipo.PERSONA_PERDIDA, Estado.LOST),
    Regla(Estado.FOLLOW, Tipo.PERSONA_LEJOS, voz="lejos", pausa_voz=T_REPETIR),
    Regla(Estado.FOLLOW, Tipo.ESQUINA_LIDAR, Estado.APPROACH),
    # Qué esquinas se avisan (y desde qué distancia) lo decide el PC (seguimiento.yaml).
    Regla(Estado.FOLLOW, Tipo.ESQUINA_VISTA, Estado.APPROACH),
    # LOST
    Regla(Estado.LOST, Tipo.PERSONA_VISTA, Estado.FOLLOW, voz="encontrado"),
    # La persona se quita y deja ver el tag: ya puede estar "perdida".
    Regla(Estado.LOST, Tipo.ESQUINA_VISTA, Estado.APPROACH),
    # Maniobra de la esquina (core/maniobra.py)
    Regla(Estado.APPROACH, Tipo.ESQUINA_ALCANZADA, Estado.SIGNAL),
    Regla(Estado.APPROACH_BLOCKED, Tipo.ESQUINA_ALCANZADA, Estado.SIGNAL),
    Regla(Estado.TURN_AROUND, Tipo.VUELTA_COMPLETA, Estado.WAIT_PERSON),
    Regla(Estado.WAIT_PERSON, Tipo.PERSONA_DETRAS, Estado.GUIDE),
    # Fase 2: si la persona deja de ir detrás, se la espera.
    Regla(Estado.GUIDE, Tipo.INICIO_ALCANZADO, Estado.DONE),
    Regla(Estado.GUIDE, Tipo.PERSONA_NO_DETRAS, Estado.WAIT_PERSON),
    # Bloqueo por objeto dinámico (core/navegacion_social.py). Sin reglas de seguimiento en
    # BLOQUEADO_DINAMICO: PERSONA_PERDIDA, PERSONA_NO_DETRAS & co. se ignoran (el PC los reemite).
    Regla(Estado.FOLLOW, Tipo.OBSTACULO_DINAMICO, Estado.BLOQUEADO_DINAMICO),
    Regla(Estado.APPROACH, Tipo.OBSTACULO_DINAMICO, Estado.BLOQUEADO_DINAMICO),
    Regla(Estado.GUIDE, Tipo.OBSTACULO_DINAMICO, Estado.BLOQUEADO_DINAMICO),
    # alguien entre el robot y la persona le tapa el tag (navegacion_social, "tapa_a_la_persona")
    Regla(Estado.LOST, Tipo.OBSTACULO_DINAMICO, Estado.BLOQUEADO_DINAMICO),
    Regla(Estado.BLOQUEADO_DINAMICO, Tipo.OBSTACULO_LIBRE, VOLVER),
)

TEMPORIZADORES = (
    Temporizador(Estado.LOST, T_BUSQUEDA, cada=T_REPETIR, voz="perdido"),
    Temporizador(Estado.APPROACH, 22.0, cada=10.0, voz="apartate"),    # tarda demasiado: algo estorba
    Temporizador(Estado.SIGNAL, T_SENAL, destino=Estado.TURN_AROUND),
    Temporizador(Estado.WAIT_PERSON, 6.0, cada=6.0, voz="ponte_detras"),
    Temporizador(Estado.BLOQUEADO_DINAMICO, T_PERMISO, voz="permiso"),          # cada=None: una vez
    Temporizador(Estado.BLOQUEADO_DINAMICO, T_BLOQUEO_MAX, destino=VOLVER),
)

VOZ_AL_ENTRAR = {Estado.APPROACH: "apartate", Estado.SIGNAL: "esquina",
                 Estado.WAIT_PERSON: "ponte_detras", Estado.GUIDE: "sigueme",
                 Estado.DONE: "llegamos", Estado.BLOQUEADO_DINAMICO: "permiso"}
VOZ_SIN_ENLACE = "sin_conexion"


class FSM:
    def __init__(self, inicial: Estado = Estado.FOLLOW, reglas: Iterable[Regla] = REGLAS,
                 temporizadores: Iterable[Temporizador] = TEMPORIZADORES):
        self.estado = inicial
        self.previo: Estado | None = None
        self.t_en_estado = 0.0
        self.congelado = False
        self.reglas = tuple(reglas)
        self.temporizadores = tuple(temporizadores)
        self.t_activo = 0.0                 # tiempo total sin contar lo congelado
        self._disparos: dict[int, int] = {}
        self._ultima_voz: dict[Regla, float] = {}
        self._usadas: set[Regla] = set()

    def info(self) -> InfoFsm:
        return InfoFsm(self.estado, self.previo, self.t_en_estado, self.congelado)

    def paso(self, dt: float, eventos: Iterable[Evento] = ()) -> list[str]:
        """Avanza `dt` segundos con los eventos del tick. Devuelve las frases que hay que decir."""
        voces: list[str] = []
        resto = []
        for e in sorted(eventos, key=lambda e: e.prioridad):
            if e.tipo == Tipo.ENLACE_CAIDO:
                if not self.congelado:
                    self.congelado = True
                    voces.append(VOZ_SIN_ENLACE)
            elif e.tipo == Tipo.ENLACE_OK:
                self.congelado = False
            else:
                resto.append(e)
        if self.congelado:
            return voces
        self.t_en_estado += dt
        self.t_activo += dt
        for e in resto:
            if self._aplicar(e, voces):
                return voces
        self._temporizar(voces)
        return voces

    def _aplicar(self, e: Evento, voces: list[str]) -> bool:
        """Aplica las reglas del estado actual a un evento. True si hubo transición."""
        for r in self.reglas:
            if r.origen != self.estado or r.evento != e.tipo or (r.si and not r.si(e)):
                continue
            if r.una_vez:
                if r in self._usadas:
                    continue
                self._usadas.add(r)
            if r.voz and self.t_activo - self._ultima_voz.get(r, -1e9) >= r.pausa_voz:
                voces.append(r.voz)
                self._ultima_voz[r] = self.t_activo
            if r.destino is not None:
                self._ir(r.destino, voces)
                return True
        return False

    def _temporizar(self, voces: list[str]) -> None:
        for i, t in enumerate(self.temporizadores):
            if t.estado != self.estado:
                continue
            n = self._disparos.get(i, 0)
            if n and t.cada is None:
                continue
            # El margen de 1 µs evita perder un tick por redondeo al acumular dt.
            if self.t_en_estado + 1e-6 < t.tras + n * (t.cada or 0.0):
                continue
            self._disparos[i] = n + 1
            if t.voz:
                voces.append(t.voz)
            if t.destino is not None:
                self._ir(t.destino, voces)
                return

    def _ir(self, nuevo: Estado | str, voces: list[str]) -> None:
        volver = nuevo is VOLVER
        if volver:                            # sin voz de entrada: el robot ya la dijo antes del bloqueo
            nuevo = self.previo or Estado.FOLLOW
        self.previo, self.estado = self.estado, nuevo
        self.t_en_estado = 0.0
        self._disparos.clear()
        if not volver and nuevo in VOZ_AL_ENTRAR:
            voces.append(VOZ_AL_ENTRAR[nuevo])
