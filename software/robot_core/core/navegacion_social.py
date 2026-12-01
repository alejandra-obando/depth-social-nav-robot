"""Navegación social, paso 1 (docs/arquitectura_v2.md §9): grilla local LiDAR, corredor frontal y
bloqueo por objetos dinámicos. Python puro. Hereda la maniobra de esquina de `NavegacionEsquina`.

  Grilla      celdas de `celda` m en el marco odom, solo dentro de una ventana centrada en el robot.
              Cada celda ocupada guarda cuándo se ocupó y su clase; cada celda vista libre (raytracing)
              guarda cuándo. Ocupada y vista libre hace menos de `t_estatico` -> DINAMICA (apareció o
              se movió); ocupada `t_estatico` sin interrupción fuera del corredor -> ESTATICA.
              Celdas que aparecen ya dentro del corredor sin haberse visto libres: DINAMICA (conservador).
              Excepto si tocan una celda ESTATICA (borde del mismo objeto que se descubre al moverse): ESTATICA.
              Y si la celda fue ESTATICA hace menos de `memoria_estatica` (un rayo rasante la liberó): ESTATICA.
              Pero las manchas de tamaño de persona cuyo centroide se desplaza a más de `v_movil` son
              DINAMICAS enteras (alguien que estaba quieto y echa a andar), aunque tocaran estáticas.
              Los puntos a menos de `radio_persona` de `estado.persona` (si es fresca) se ignoran.
  Corredor    rectángulo delante del robot (en FOLLOW apunta hacia la persona).
  Regla 4/8   solo en FOLLOW, APPROACH y GUIDE: >= `min_celdas` dinámicas en el corredor ->
              OBSTACULO_DINAMICO y STOP. En BLOQUEADO_DINAMICO el tiempo cuenta por ZONA: mientras
              el corredor siga ocupado (por cualquier celda) no se reinicia; libre `t_libre` ->
              OBSTACULO_LIBRE {"motivo": "libre"}; ocupado `t_estatico_forzado` -> las celdas del
              corredor pasan a ESTATICAS y OBSTACULO_LIBRE {"motivo": "estatico"}.
  Tapada     FOLLOW y LOST: si el PC dejó de ver el tag (persona `predicha`, de menos de `edad_tapada`)
              y hay >= `min_celdas` celdas ocupadas en la línea de vista hacia ella, alguien se metió en
              medio: OBSTACULO_DINAMICO {"motivo": "tapa_a_la_persona"} y STOP ("Permiso"), en vez de que
              el PC la dé por perdida y se ponga a buscarla girando. Se libera cuando el PC la vuelve a
              ver (línea libre `t_libre`); si a los 8 s sigue tapada, se suelta y ya no se espera hasta verla.
  Datos viejos  scan u odometría más viejos que su límite no actualizan la grilla. Parar por eso
              sería demasiado agresivo (freno_lidar y el árbitro ya protegen): no se emiten eventos
              nuevos y se mantiene la salida heredada. En BLOQUEADO_DINAMICO se sigue en STOP, el
              plazo de 8 s corre y el contador de corredor libre se reinicia (hay que verlo libre).

Evasión VFH (paso 2). Se usa `core/vfh.py` con las celdas ocupadas en base_link y el radio del robot
              (0.163 m del frente) más `margen_vfh`. Si ninguna ruta es libre: STOP (la FSM no cambia).
  FOLLOW      >= `min_celdas` celdas ESTATICAS en el corredor hacia la persona (incluidas las
              reclasificadas a los 8 s) -> OVERRIDE con VFH hacia `estado.persona` (fresca), hasta
              `v_evasion`. Vuelve a PASS tras `t_libre_evasion` con el corredor libre de estáticas.
              Sin persona fresca no hay OVERRIDE.
  APPROACH    igual, con el corredor hacia la esquina; el cmd de VFH reemplaza al de la maniobra
              heredada (no durante los 5 s de espera, ni con un evento de llegada, ni a menos de
              `sin_evasion_a` del tag).
  GUIDE       la ruta al revés es de `NavegacionEsquina._guiar` (core/maniobra.py). Si hay >=
              `min_celdas` celdas ESTATICAS en el corredor hacia el punto de la ruta que persigue
              (`_mira`), VFH hacia ese punto a `v_guia` de la maniobra (modo PASS) hasta `t_libre_evasion` con el
              corredor libre; entonces vuelve el cmd de la ruta. No hay VFH mientras `afinando` (tag
              de llegada) ni si hay evento de llegada; sí bloqueo dinámico y STOP.
              Con `plan_en_guia` (por defecto) eso queda solo de respaldo: la grilla alimenta un mapa de
              toda la diagonal (`MapaGlobal`, no se borra al salir de la ventana) y la vuelta sigue el camino
              más barato al inicio (core/planificador.py: celdas conocidas, cerca de la ruta de ida, lejos
              de los obstáculos), replaneado cada `t_replan`, en curva y con giro máximo `w_plan`.
DONE          STOP.

Pendiente: barrido virtual de profundidad en `_rayos`.
"""
from __future__ import annotations

import logging
import math
import threading
from dataclasses import dataclass

from .estado import Estado, EstadoGlobal, Modo, Pose
from .eventos import Evento, Tipo
from .maniobra import NavegacionEsquina, ParamsManiobra
from .navegacion import Barrido, Profundidad, SalidaNavegacion
from .planificador import MapaGlobal, ParamsPlan, diagnostico, planear
from .vfh import VFH

NUEVA, DINAMICA, ESTATICA = "nueva", "dinamica", "estatica"
CON_BLOQUEO = (Estado.FOLLOW, Estado.APPROACH, Estado.GUIDE)


@dataclass(frozen=True)
class ParamsNavegacion:
    celda: float = 0.10                 # [m]
    ventana: float = 4.0                # [m] lado del cuadrado centrado en el robot
    t_estatico: float = 1.0             # [s]
    t_libre: float = 0.5                # [s] corredor libre para desbloquear
    t_estatico_forzado: float = 8.0     # [s] bloqueado -> las celdas pasan a estáticas
    memoria_estatica: float = 30.0      # [s] una celda ESTATICA que un rayo rasante liberó vuelve ESTATICA
                                        # si se reocupa antes de este plazo (si no: falso "Permiso")
    min_celdas: int = 2                 # celdas dinámicas en el corredor para bloquear (filtra ruido)
    # manchas que se desplazan: una persona que estaba quieta (sus celdas ya ESTATICAS) y echa a andar
    v_movil: float = 0.3                # [m/s] una mancha más rápida que esto es DINAMICA entera
    t_movil: float = 0.4                # [s] ventana mínima para medir su desplazamiento
    d_movil: float = 0.12               # [m] desplazamiento mínimo (el ruido del centroide es menor)
    tam_movil: float = 0.7              # [m] manchas más grandes (paredes, filas de cajas) no se siguen
    # alguien entre el robot y la persona seguida le tapa el tag: parar y pedir permiso, no buscarla
    tapar: bool = True
    edad_tapada: float = 9.0            # [s] predicción más vieja: ya no se sabe dónde está (en el examen
                                        # a la persona perdida se le pide parar; > t_estatico_forzado)
    semiancho_vista: float = 0.15       # [m] banda alrededor de la línea robot -> persona
    margen_vista: float = 0.35          # [m] la banda acaba antes de la persona (sus propias piernas)
    # corredor, en base_link
    frente: float = 0.163               # x del frente del robot
    semiancho: float = 0.153 + 0.08     # huella + margen por lado
    largo: float = 0.6                  # desde el frente
    corredor_a_persona: bool = True     # en FOLLOW el corredor apunta a la persona
    giro_max_corredor: float = 0.8      # [rad]
    radio_persona: float = 0.45         # [m]
    # LiDAR LD19 respecto a base_link
    laser_x: float = 0.089
    laser_yaw: float = -math.pi / 2
    submuestreo_libre: int = 2          # raytracing de liberación cada n rayos
    alcance_libre: float = 3.0          # [m] máximo para liberar celdas
    # antigüedades máximas [s]
    edad_scan: float = 0.3
    edad_odom: float = 0.5
    edad_persona: float = 0.5
    # evasión VFH (FOLLOW, APPROACH, GUIDE)
    margen_vfh: float = 0.10            # [m] holgura sobre el radio del robot
    v_evasion: float = 0.12             # [m/s]
    t_libre_evasion: float = 0.5        # [s] corredor sin estáticas para volver a PASS
    d_persona_min: float = 0.6          # [m] FOLLOW con VFH no se acerca más a la persona
    fuera_ruta: float = 0.25            # [m] GUIDE más lejos de la ruta que esto: se saltan los puntos pasados
    mira_vfh: float = 1.0               # [m] GUIDE: VFH apunta a un punto de la ruta al menos así de lejos
    giro_adelante: float = 0.4          # [rad] más desviado que esto: solo gira
    sin_evasion_a: float = 1.1          # [m] APPROACH: más cerca del tag no hay VFH (su soporte y la pared
                                        # no son un obstáculo que rodear)
    # GUIDE con mapa de la diagonal y camino planeado (core/planificador.py)
    plan_en_guia: bool = True           # False: la vuelta de antes (ruta al revés + VFH)
    t_replan: float = 0.5               # [s]
    mirada_plan: float = 0.5            # [m] persigue el punto del camino a esta distancia
    w_plan: float = 0.35                # [rad/s] giro máximo siguiendo el camino (antes 0.5)
    giro_en_sitio: float = 1.4          # [rad] error de rumbo desde el que gira quieto (antes 0.6)
    plan_en_hilo: bool = False          # True en la Pi (__main__): allí un plan tarda 50-120 ms, más que un
                                        # tick; el tick sigue con el plan anterior. Las pruebas: en el tick


class NavegacionSocial(NavegacionEsquina):
    def __init__(self, params: ParamsNavegacion = ParamsNavegacion(),
                 maniobra: ParamsManiobra = ParamsManiobra()):
        super().__init__(maniobra)
        self.g = params
        self._ocup: dict[tuple[int, int], list] = {}    # celda -> [t_primera_ocupacion, clase]
        self._libre: dict[tuple[int, int], float] = {}  # celda -> t_ultima_libre
        self._fue_estatica: dict[tuple[int, int], float] = {}  # celda ESTATICA liberada -> t de liberación
        self._pistas: list[list[tuple[float, float, float]]] = []  # manchas seguidas: [(t, x, y)]
        self._tapada_liberada = False                   # ya se esperó 8 s a que se quitara el que tapa
        self._t_scan: int | None = None
        self._cor = (0.0, 0.0, 1.0, 0.0)                # origen (x, y) y dirección (cos, sin) en odom
        self._t_bloq: float | None = None
        self._t_libre0: float | None = None
        self.vfh = VFH(radio=params.frente, margen=params.margen_vfh)
        self._evadiendo = False
        self._t_sin_est: float | None = None
        self.mapa = MapaGlobal(ParamsPlan(celda=params.celda))
        self.plan: list[tuple[float, float]] | None = None
        self._hilo_plan: threading.Thread | None = None
        self._sin_camino = False                        # el último plan no encontró camino
        self._t_plan: float | None = None

    # ------------------------------------------------------------------ tick
    def tick(self, scan, obstaculos_profundidad, odom: Pose | None, estado: EstadoGlobal) -> SalidaNavegacion:
        salida = super().tick(scan, obstaculos_profundidad, odom, estado)
        nombre = estado.fsm.estado
        t = estado.t_ns / 1e9
        valido = self._actualizar(scan, obstaculos_profundidad, odom, estado, t)
        if nombre != Estado.BLOQUEADO_DINAMICO:
            self._t_bloq = self._t_libre0 = None
        if nombre not in CON_BLOQUEO:
            self._evadiendo, self._t_sin_est = False, None
        if nombre == Estado.DONE:
            return SalidaNavegacion(Modo.STOP, cmd=(0.0, 0.0))
        if nombre == Estado.BLOQUEADO_DINAMICO:
            return self._bloqueado(odom, estado, t, valido)
        if nombre in (Estado.FOLLOW, Estado.LOST) and valido and self.g.tapar:
            p = estado.persona
            if p is not None and not p.predicha:
                self._tapada_liberada = False           # la vio otra vez: puede volver a esperarla
            n = 0 if self._tapada_liberada else self._celdas_tapando(odom, p)
            if n >= self.g.min_celdas:                  # el PC no la ve y hay algo en medio
                return SalidaNavegacion(Modo.STOP, cmd=(0.0, 0.0), eventos=[
                    Evento(Tipo.OBSTACULO_DINAMICO, {"celdas": n, "motivo": "tapa_a_la_persona"})])
        if nombre in CON_BLOQUEO and valido:
            dinamicas, _ = self._corredor_celdas()
            if dinamicas >= self.g.min_celdas:
                return SalidaNavegacion(Modo.STOP, cmd=(0.0, 0.0),
                                        eventos=[Evento(Tipo.OBSTACULO_DINAMICO, {"celdas": dinamicas})])
        if nombre in CON_BLOQUEO and valido and not estado.fsm.congelado:
            return self._evadir(salida, odom, estado, t)
        return salida

    # ------------------------------------------------------------------ evasión (FOLLOW, APPROACH, GUIDE)
    def _evadir(self, salida: SalidaNavegacion, odom: Pose, estado: EstadoGlobal, t: float) -> SalidaNavegacion:
        g = self.g
        nombre = estado.fsm.estado
        follow, guia = nombre == Estado.FOLLOW, nombre == Estado.GUIDE
        v_tope = self.p.v_guia if guia else g.v_evasion
        if guia:                                        # persigue el punto de la ruta de vuelta
            if g.plan_en_guia and not salida.eventos and self._mira is not None:
                plan = self._seguir_plan(odom, t)       # también a menos de 1 m del inicio (afinando):
                if plan is not None:                    # solo el tag de llegada visto le pasa el mando
                    return plan                         # a la maniobra (`_mira` None)
            if salida.eventos or self.afinando or self._mira is None:
                self._evadiendo, self._t_sin_est = False, None
                return salida
            self._rebasar(odom)
            objetivo = self._adelante(odom)
            restante = math.hypot(objetivo[0] - odom.x, objetivo[1] - odom.y)
            # aunque esté de espaldas a la meta; y hacia `_mira`, que es adonde irá la maniobra al soltar
            cors = (self._corredor_hacia(odom, objetivo, math.pi), self._corredor_hacia(odom, self._mira, math.pi))
        elif follow:
            p = estado.persona
            objetivo = (p.x, p.y) if p is not None and p.edad <= g.edad_persona else None
            restante = None if objetivo is None else math.hypot(objetivo[0] - odom.x, objetivo[1] - odom.y) - g.d_persona_min
            cors = (self._cor,)
        else:
            objetivo = self._meta(estado)
            pegado = objetivo is not None and math.dist((odom.x, odom.y), objetivo) <= g.sin_evasion_a
            if salida.eventos or not self._espero or pegado:   # llegó, espera o ya está en el tag
                self._evadiendo, self._t_sin_est = False, None
                return salida
            restante = None if objetivo is None else math.hypot(objetivo[0] - odom.x, objetivo[1] - odom.y) - self.p.distancia
            cors = (self._corredor_hacia(odom, objetivo),)
        if objetivo is None:
            self._evadiendo, self._t_sin_est = False, None
            return salida
        hay = any(sum(o[1] == ESTATICA and self._en_corredor_celda(c, cor) for c, o in self._ocup.items())
                  >= g.min_celdas for cor in cors)
        if hay:
            self._evadiendo, self._t_sin_est = True, None
        elif self._evadiendo:
            self._t_sin_est = t if self._t_sin_est is None else self._t_sin_est
            if t - self._t_sin_est >= g.t_libre_evasion:
                self._evadiendo = False
        if not self._evadiendo:
            self.vfh.reiniciar()
            return salida
        cmd = self._cmd_vfh(odom, objetivo, restante, v_tope)
        if cmd is None:
            return SalidaNavegacion(Modo.STOP, cmd=(0.0, 0.0))
        return SalidaNavegacion(Modo.OVERRIDE if follow else Modo.PASS, cmd=cmd)

    def _seguir_plan(self, odom: Pose, t: float) -> SalidaNavegacion | None:
        """GUIDE: sigue el camino planeado al inicio sobre el mapa de la diagonal. None si no hay camino
        (queda la vuelta de antes)."""
        g, p = self.g, self.p
        if self._t_plan is None or t - self._t_plan >= g.t_replan:
            self._t_plan = t
            args = ((odom.x, odom.y), self.ruta[0], list(reversed(self.ruta)))
            if not g.plan_en_hilo:
                self._planear_en_hilo(self.mapa, *args)
            elif self._hilo_plan is None or not self._hilo_plan.is_alive():
                self._hilo_plan = threading.Thread(target=self._planear_en_hilo, args=(self.mapa.foto(), *args),
                                                   name="plan_vuelta", daemon=True)
                self._hilo_plan.start()
        plan = self.plan                # el otro hilo puede cambiar `self.plan`: se lee una sola vez
        if not plan:
            if not self._sin_camino and self._hilo_plan is not None and self._hilo_plan.is_alive():
                return SalidaNavegacion(cmd=(0.0, 0.0))      # el primer plan de la vuelta aún se calcula
            return None                 # sin camino: la vuelta de antes (con el `_i` que dejó la maniobra)
        self._i = None                  # la maniobra busca el punto de la ruta más cercano en cada tick:
        aqui = (odom.x, odom.y)         # al acercarse al inicio, retoma ella
        k = min(range(len(plan)), key=lambda j: math.dist(aqui, plan[j]))
        while k < len(plan) - 1 and math.dist(aqui, plan[k]) < g.mirada_plan:
            k += 1
        x, y = plan[k]
        self._mira = (x, y)
        e = math.atan2(math.sin(math.atan2(y - odom.y, x - odom.x) - odom.yaw),
                       math.cos(math.atan2(y - odom.y, x - odom.x) - odom.yaw))
        w = max(-g.w_plan, min(g.w_plan, p.kp_w * e))
        if abs(e) >= g.giro_en_sitio:   # el camino quedó detrás: gira quieto
            return SalidaNavegacion(cmd=(0.0, math.copysign(max(abs(w), p.w_min), w)))
        v = p.v_guia * (1.0 - abs(e) / g.giro_en_sitio)          # en curva: más despacio cuanto más gira
        return SalidaNavegacion(cmd=(max(v, p.v_min), w))

    def _planear_en_hilo(self, mapa, robot, inicio, ruta) -> None:
        log = logging.getLogger("robot_core")
        try:
            plan = planear(mapa, robot, inicio, ruta)
        except Exception:                                       # sin plan: queda la vuelta de antes
            log.exception("planificador")
            plan = None
        if plan is None and not self._sin_camino:               # una vez por racha: por qué no hay camino
            log.warning("plan de vuelta: SIN CAMINO (queda la vuelta de antes) %s", diagnostico(mapa, robot, inicio))
        self._sin_camino = plan is None
        self.plan = plan                # una asignación: el tick ve el plan viejo o el nuevo

    def _rebasar(self, odom: Pose) -> None:
        """Con el rodeo el robot queda a más de `mira` de los puntos de la ruta que pasó de lado y la
        maniobra no los da por alcanzados: se saltan los que ya quedaron atrás (proyección sobre el
        tramo), solo si está evadiendo o a más de `fuera_ruta` de la ruta."""
        ruta, aqui = self.ruta, (odom.x, odom.y)
        if self._i is None or not (self._evadiendo or min(math.dist(aqui, q) for q in ruta) > self.g.fuera_ruta):
            return
        while self._i > 0:
            ax, ay = ruta[self._i]
            bx, by = ruta[self._i - 1]
            if (aqui[0] - ax) * (bx - ax) + (aqui[1] - ay) * (by - ay) <= 0.0:
                break
            self._i -= 1
        self._mira = ruta[self._i]

    def _adelante(self, odom: Pose) -> tuple[float, float]:
        """Punto de la ruta que sigue al `_mira` y está a `mira_vfh` o más del robot (o el inicio): meta
        de VFH. Apuntar al `_mira`, pegado al obstáculo, hace que el rodeo oscile con la maniobra."""
        j = self._i
        while j > 0 and math.dist((odom.x, odom.y), self.ruta[j]) < self.g.mira_vfh:
            j -= 1
        return self.ruta[j]

    def _cmd_vfh(self, odom: Pose, objetivo, restante: float, v_tope: float) -> tuple[float, float] | None:
        """go-to-goal con VFH hacia `objetivo` (x, y en odom). None si no hay hueco."""
        p, g = self.p, self.g
        c, s = math.cos(odom.yaw), math.sin(odom.yaw)
        puntos = []
        for cel in self._ocup:
            dx, dy = (cel[0] + .5) * g.celda - odom.x, (cel[1] + .5) * g.celda - odom.y
            puntos.append((c * dx + s * dy, -s * dx + c * dy))
        dx, dy = objetivo[0] - odom.x, objetivo[1] - odom.y
        rumbo = math.atan2(-s * dx + c * dy, c * dx + s * dy)
        direccion, factor = self.vfh(puntos, rumbo)
        if direccion is None:
            return None
        w = max(-p.w_max, min(p.w_max, p.kp_w * direccion))
        v = 0.0
        if abs(direccion) < g.giro_adelante:
            v = max(min(p.kp_v * restante, v_tope), 0.0) * math.cos(direccion) ** 2 * factor
            if v > 0 and factor > 0.2:
                v = max(v, p.v_min)
        elif abs(direccion) > 0.1:
            w = math.copysign(max(abs(w), p.w_min), w)
        return (v, w)

    def _bloqueado(self, odom, estado, t: float, valido: bool) -> SalidaNavegacion:
        g = self.g
        if self._t_bloq is None:
            self._t_bloq, self._t_libre0 = t, None
        stop = SalidaNavegacion(Modo.STOP, cmd=(0.0, 0.0))
        if valido:
            _, ocupado = self._corredor_celdas()
            tapada = self._celdas_tapando(odom, estado.persona) >= g.min_celdas
            if ocupado or tapada:
                self._t_libre0 = None
            elif self._t_libre0 is None:
                self._t_libre0 = t
        else:
            self._t_libre0 = None
        if self._t_libre0 is not None and t - self._t_libre0 >= g.t_libre:
            return SalidaNavegacion(Modo.STOP, cmd=(0.0, 0.0),
                                    eventos=[Evento(Tipo.OBSTACULO_LIBRE, {"motivo": "libre"})])
        if t - self._t_bloq >= g.t_estatico_forzado:
            if self._celdas_tapando(odom, estado.persona) >= g.min_celdas:
                self._tapada_liberada = True            # sigue tapada tras 8 s: que la busque el PC
            for c, o in self._ocup.items():
                if self._en_corredor_celda(c):
                    o[1] = ESTATICA
            return SalidaNavegacion(Modo.STOP, cmd=(0.0, 0.0),
                                    eventos=[Evento(Tipo.OBSTACULO_LIBRE, {"motivo": "estatico"})])
        return stop

    # ------------------------------------------------------------------ grilla
    def _actualizar(self, scan, prof, odom, estado, t: float) -> bool:
        """Actualiza la grilla con el scan nuevo. True si scan y odom están al día."""
        g = self.g
        if scan is None or odom is None:
            return False
        if (estado.t_ns - scan.t_ns) / 1e9 > g.edad_scan or (estado.t_ns - odom.t_ns) / 1e9 > g.edad_odom:
            return False
        self._fijar_corredor(odom, estado)
        if scan.t_ns != self._t_scan:       # el LD19 va a 10 Hz y el tick a 20 Hz
            self._t_scan = scan.t_ns
            self._integrar(scan, prof, odom, estado, t)
        return True

    def _rayos(self, scan, prof, odom: Pose):
        """((x, y) del sensor, [(ángulo, rango, impacto)]) en odom. Aquí se sumará un barrido virtual
        de profundidad (`prof`), con su propio origen: devolver también el origen por rayo."""
        g = self.g
        sx = odom.x + g.laser_x * math.cos(odom.yaw)
        sy = odom.y + g.laser_x * math.sin(odom.yaw)
        a0 = odom.yaw + g.laser_yaw + scan.angulo_min
        rmax = scan.rango_max
        rayos = []
        for i, r in enumerate(scan.rangos):
            impacto = math.isfinite(r) and scan.rango_min <= r < rmax
            if not impacto and not (r >= rmax or r == math.inf):
                continue                    # NaN o menor que rango_min: sin información
            rayos.append((a0 + i * scan.incremento, r if impacto else rmax / 2, impacto))
        return (sx, sy), rayos

    def _integrar(self, scan, prof, odom: Pose, estado, t: float) -> None:
        g, res = self.g, self.g.celda
        ocup, libre = self._ocup, self._libre
        (sx, sy), rayos = self._rayos(scan, prof, odom)
        persona = estado.persona
        if persona is not None and persona.edad > g.edad_persona:
            persona = None
        # ventana en índices de celda
        m = g.ventana / 2
        ix0, ix1 = math.floor((odom.x - m) / res), math.floor((odom.x + m) / res)
        iy0, iy1 = math.floor((odom.y - m) / res), math.floor((odom.y + m) / res)
        # 1. celdas ocupadas por este scan y sus rayos
        nuevas: set[tuple[int, int]] = set()
        trazar = []
        for k, (ang, r, impacto) in enumerate(rayos):
            c, s = math.cos(ang), math.sin(ang)
            if impacto:
                px, py = sx + r * c, sy + r * s
                if persona is not None and math.hypot(px - persona.x, py - persona.y) < g.radio_persona:
                    pass                    # la persona seguida no es obstáculo
                else:
                    ix, iy = math.floor(px / res), math.floor(py / res)
                    if ix0 <= ix <= ix1 and iy0 <= iy <= iy1:
                        nuevas.add((ix, iy))
            if k % g.submuestreo_libre == 0:
                trazar.append((c, s, min(r - res if impacto else r, g.alcance_libre)))
        # 2. liberación: celdas entre el sensor y el impacto, vistas libres
        paso = res * 0.75
        for c, s, d in trazar:
            for j in range(1, int(d / paso) + 1):
                x, y = sx + j * paso * c, sy + j * paso * s
                cel = (math.floor(x / res), math.floor(y / res))
                if cel in nuevas or not (ix0 <= cel[0] <= ix1 and iy0 <= cel[1] <= iy1):
                    continue
                libre[cel] = t
                o = ocup.pop(cel, None)
                if o is not None and o[1] == ESTATICA:
                    self._fue_estatica[cel] = t
        # 3. ocupación
        for cel in nuevas:
            if cel in ocup:
                continue
            tl = libre.get(cel)
            reciente = tl is not None and t - tl < g.t_estatico
            te = self._fue_estatica.get(cel)
            if te is not None and t - te < g.memoria_estatica:
                ocup[cel] = [t, ESTATICA]       # borde de un objeto fijo que un rayo rasante había liberado
            elif (reciente or self._en_corredor_celda(cel)) and self._borde_estatico(cel):
                ocup[cel] = [t, ESTATICA]       # el borde de un objeto estático se descubre al moverse el robot
            else:
                ocup[cel] = [t, DINAMICA if reciente or self._en_corredor_celda(cel) else NUEVA]
        # 3b. manchas que se desplazan (una persona que arranca): todas sus celdas DINAMICAS
        for cel in self._moviles(nuevas, t):
            ocup[cel] = [t, DINAMICA]
            self._fue_estatica.pop(cel, None)
        # 4. persona, poda y estáticas
        if persona is not None:
            r2 = g.radio_persona ** 2
            for cel in [c for c in ocup if ((c[0] + .5) * res - persona.x) ** 2
                        + ((c[1] + .5) * res - persona.y) ** 2 < r2]:
                if ocup.pop(cel)[1] == ESTATICA:     # la persona pasa junto a un objeto fijo: al
                    self._fue_estatica[cel] = t      # alejarse, el objeto no es un obstáculo nuevo
        for d in (ocup, libre, self._fue_estatica):
            for cel in [c for c in d if not (ix0 <= c[0] <= ix1 and iy0 <= c[1] <= iy1)]:
                del d[cel]
        for cel, o in ocup.items():
            if o[1] != ESTATICA and t - o[0] >= g.t_estatico and not self._en_corredor_celda(cel):
                o[1] = ESTATICA
        # 5. mapa de toda la diagonal (no se poda con la ventana)
        self.mapa.integrar([c for c, o in ocup.items() if o[1] == ESTATICA],
                           [c for c, tl in libre.items() if tl == t], (odom.x, odom.y))

    def _moviles(self, nuevas: set, t: float) -> list:
        """Agrupa las celdas impactadas en este scan en manchas (8 vecinas) y sigue cada mancha de
        tamaño de persona entre scans por su centroide (odom). Devuelve las celdas de las manchas que
        se desplazaron a más de `v_movil` en al menos `t_movil` s. Sin esto, alguien que estaba quieto
        y echa a andar contagia ESTATICA a cada celda nueva (`_borde_estatico`) y el robot lo rodea
        en vez de parar y pedir permiso."""
        g, res = self.g, self.g.celda
        pendientes, salida, pistas = set(nuevas), [], []
        previas = list(self._pistas)
        while pendientes:
            semilla = pendientes.pop()
            comp, cola = [semilla], [semilla]
            while cola:
                cx, cy = cola.pop()
                for i in (-1, 0, 1):
                    for j in (-1, 0, 1):
                        v = (cx + i, cy + j)
                        if v in pendientes:
                            pendientes.discard(v)
                            comp.append(v)
                            cola.append(v)
            xs = [(c[0] + .5) * res for c in comp]
            ys = [(c[1] + .5) * res for c in comp]
            if max(max(xs) - min(xs), max(ys) - min(ys)) > g.tam_movil:
                continue
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            j = min(range(len(previas)), key=lambda k: math.dist(previas[k][-1][1:], (mx, my)), default=None)
            hist = []
            if j is not None and math.dist(previas[j][-1][1:], (mx, my)) < 0.5:
                hist = previas.pop(j)
            hist = [h for h in hist if t - h[0] <= 1.0] + [(t, mx, my)]
            pistas.append(hist)
            viejos = [h for h in hist if t - h[0] >= g.t_movil]
            if viejos:
                t0, x0, y0 = viejos[0]
                d = math.hypot(mx - x0, my - y0)
                if d >= g.d_movil and d / (t - t0) >= g.v_movil:
                    salida.extend(comp)
        self._pistas = pistas
        return salida

    def _borde_estatico(self, cel) -> bool:
        """Hay una celda ESTATICA vecina (8 vecinas): la celda nueva es parte de ese objeto."""
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                o = self._ocup.get((cel[0] + i, cel[1] + j))
                if o is not None and o[1] == ESTATICA and (i or j):
                    return True
        return False

    # ------------------------------------------------------------------ corredor
    def _fijar_corredor(self, odom: Pose, estado: EstadoGlobal) -> None:
        g = self.g
        ang = 0.0
        previo = estado.fsm.previo if estado.fsm.estado == Estado.BLOQUEADO_DINAMICO else estado.fsm.estado
        p = estado.persona
        if g.corredor_a_persona and previo == Estado.FOLLOW and p is not None and p.edad <= g.edad_persona:
            dx, dy = p.x - odom.x, p.y - odom.y
            c, s = math.cos(odom.yaw), math.sin(odom.yaw)
            ang = math.atan2(-s * dx + c * dy, c * dx + s * dy)       # rumbo a la persona en base_link
            ang = max(-g.giro_max_corredor, min(g.giro_max_corredor, ang))
        d = odom.yaw + ang
        self._cor = (odom.x + g.frente * math.cos(odom.yaw), odom.y + g.frente * math.sin(odom.yaw),
                     math.cos(d), math.sin(d))

    def _corredor_hacia(self, odom: Pose, objetivo, giro_max: float | None = None) -> tuple[float, float, float, float]:
        """Corredor como `_cor`, apuntando hacia `objetivo` (x, y en odom), como mucho `giro_max`
        (por defecto `giro_max_corredor`) respecto al frente del robot."""
        g = self.g
        giro_max = g.giro_max_corredor if giro_max is None else giro_max
        ang = math.atan2(objetivo[1] - odom.y, objetivo[0] - odom.x) - odom.yaw
        ang = max(-giro_max, min(giro_max, math.atan2(math.sin(ang), math.cos(ang))))
        d = odom.yaw + ang
        return (odom.x + g.frente * math.cos(odom.yaw), odom.y + g.frente * math.sin(odom.yaw),
                math.cos(d), math.sin(d))

    def _en_corredor_celda(self, cel, cor=None) -> bool:
        res = self.g.celda
        fx, fy, c, s = cor or self._cor
        dx, dy = (cel[0] + .5) * res - fx, (cel[1] + .5) * res - fy
        u, v = dx * c + dy * s, -dx * s + dy * c
        return 0.0 <= u <= self.g.largo and abs(v) <= self.g.semiancho

    def _celdas_tapando(self, odom: Pose | None, persona) -> int:
        """Celdas ocupadas (de cualquier clase) en la línea de vista del robot a la persona, si el PC
        dejó de ver su tag hace poco (`predicha`): alguien se metió en medio. 0 si la ve o no hay a quién."""
        g = self.g
        if odom is None or persona is None or not persona.predicha or persona.edad > g.edad_tapada:
            return 0
        x0, y0 = odom.x + g.frente * math.cos(odom.yaw), odom.y + g.frente * math.sin(odom.yaw)
        dx, dy = persona.x - x0, persona.y - y0
        largo = math.hypot(dx, dy) - g.margen_vista
        if largo <= 0.0:
            return 0
        c, s = dx / (largo + g.margen_vista), dy / (largo + g.margen_vista)
        n = 0
        for cel in self._ocup:
            ex, ey = (cel[0] + .5) * g.celda - x0, (cel[1] + .5) * g.celda - y0
            u, v = ex * c + ey * s, -ex * s + ey * c
            n += 0.0 <= u <= largo and abs(v) <= g.semiancho_vista
        return n

    def _corredor_celdas(self) -> tuple[int, bool]:
        """(celdas dinámicas o nuevas en el corredor, hay alguna celda ocupada en el corredor)."""
        din, total = 0, 0
        for cel, o in self._ocup.items():
            if self._en_corredor_celda(cel):
                total += 1
                din += o[1] != ESTATICA
        return din, total > 0
