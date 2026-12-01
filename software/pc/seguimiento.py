"""Lógica del seguimiento de la persona (docs/arquitectura_v2.md §8). Sin sockets ni cámaras.

`Seguidor.procesar()` recibe, por cada cuadro, los tags de la persona (uno por pierna) y el último
STATE, y devuelve el (vx, w), los eventos y la estimación de la persona.

El PC no fija estados: mira el estado de la FSM que llega en STATE y emite eventos. Si el estado
no concuerda con lo que ve (p. ej. tras un corte de red), repite el evento.

  presencia:  NUNCA ──3 cuadros seguidos──> VISTA ──t_perdida sin tag──> PERDIDA
              PERDIDA ──3 cuadros seguidos, o un tag a < 1 m de la predicción──> VISTA

Sin haber visto nunca a la persona el cmd es (0, 0): el robot no se mueve ni la busca.

Además avisa de lo que ven las cámaras para la maniobra de la esquina (la mueve el robot, no el PC):
ESQUINA_VISTA cuando un tag de esquina está cerca y PERSONA_DETRAS cuando, al final, la cámara
trasera ve a la persona detrás.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field, fields
from pathlib import Path

import numpy as np
import yaml

from estimacion import (FusionPiernas, HistorialOdom, KalmanPersona, MontajeCamara, a_odom, envolver,
                        polar)

AQUI = Path(__file__).resolve().parent
ROL = "persona_espalda"
ROL_DETRAS = "persona_pecho"        # el tag que ve la cámara trasera
DT_MAX = 0.1               # un hueco de video no cuenta como ausencia ni acelera las rampas
ESTADO_VIEJO_S = 0.5       # sin STATE más reciente que esto no se manda movimiento


@dataclass(frozen=True)
class Params:
    d_objetivo: float = 0.9
    d_aviso: float = 1.2
    d_maxima: float = 1.5
    d_cerca: float = 1.1
    d_minima: float = 0.55
    v_max: float = 0.19
    w_max: float = 1.0
    kp_distancia: float = 0.6
    k_persona: float = 0.8
    kp_rumbo: float = 1.4
    zona_muerta_rumbo: float = 0.04
    acel_v: float = 0.35
    frenado_v: float = 0.8
    acel_w: float = 3.0
    t_perdida: float = 0.4
    cuadros_confirmar: int = 3
    d_recuperar: float = 1.0
    t_avance: float = 1.5
    factor_avance: float = 0.5
    d_avance_min: float = 0.6
    umbral_giro: float = 0.07
    umbral_lado: float = 0.14
    anticipo: float = 0.35
    alcance: float = 1.75
    retorno: float = 1.05
    alcance_max: float = 2.6
    w_buscar: float = 0.4


@dataclass(frozen=True)
class ParamsEsquina:
    roles: tuple = ("esquina_inicio", "esquina_lejana")   # esquinas que se avisan
    activar: float = 1.8         # [m] desde base_link: más cerca que esto, ESQUINA_VISTA
    detras: float = 1.8          # [m] a la cámara trasera: la persona ya está detrás
    t_detras: float = 1.0        # [s] seguidos viéndola


@dataclass(frozen=True)
class ParamsGuia:
    """GUIDE: la persona va detrás y la ve la cámara trasera (C270)."""
    suavizado: float = 0.5       # peso de la medida nueva (1 = último valor)
    salto: float = 0.4           # [m] más lejos que esto de la anterior: no se suaviza
    memoria_s: float = 0.5       # [s] la anterior deja de valer para suavizar


@dataclass(frozen=True)
class Config:
    params: Params = field(default_factory=Params)
    esquina: ParamsEsquina = field(default_factory=ParamsEsquina)
    camara: MontajeCamara = field(default_factory=MontajeCamara)
    margen_min: float = 30.0
    camara_c270: MontajeCamara = field(default_factory=lambda: MontajeCamara(-0.147, 0.0, np.pi, 0.82))
    guia: ParamsGuia = field(default_factory=ParamsGuia)


def cargar_config(ruta: str | Path = AQUI / "seguimiento.yaml") -> Config:
    d = yaml.safe_load(Path(ruta).read_text()) or {}
    s = d.get("seguimiento", {})
    desconocidos = set(s) - {f.name for f in fields(Params)}
    if desconocidos:
        raise ValueError(f"parametros desconocidos en {ruta}: {sorted(desconocidos)}")
    esquina = dict(d.get("esquina", {}))
    if "roles" in esquina:
        esquina["roles"] = tuple(esquina["roles"])
    base = Config()
    return Config(Params(**s), ParamsEsquina(**esquina), MontajeCamara(**d.get("camara_d415", {})),
                  float(d.get("deteccion", {}).get("margen_min", 30.0)),
                  MontajeCamara(**{**vars(base.camara_c270), **d.get("camara_c270", {})}),
                  ParamsGuia(**d.get("guia", {})))


@dataclass
class Salida:
    vx: float = 0.0
    w: float = 0.0
    eventos: list = field(default_factory=list)    # nombres de evento
    datos: dict = field(default_factory=dict)      # {evento: datos} de los que los llevan
    esquina: float | None = None                   # [m] de base_link a la esquina avisada
    persona: dict | None = None                    # estimación en odom para el CMD
    modo: str = "quieto"                           # quieto | seguir | avanzar | buscar (depuración)
    presencia: str = "NUNCA"
    lado: float = 0.0                              # hacia dónde se busca: +1 izquierda, -1 derecha
    distancia: float | None = None                 # [m] estimada desde base_link
    rumbo: float | None = None                     # [rad]


class ControlSeguir:
    """FOLLOW: mantiene d_objetivo apuntando a donde está la persona (Gockley et al. 2007)."""

    def __init__(self, p: Params):
        self.p = p

    def __call__(self, d: float, rumbo: float, v_persona: float) -> tuple[float, float]:
        p = self.p
        # La anticipación se desvanece al acercarse a d_objetivo - 0.2 para no empujar a la persona.
        peso = min(max((d - (p.d_objetivo - 0.2)) / 0.2, 0.0), 1.0)
        v = p.kp_distancia * (d - p.d_objetivo) + peso * p.k_persona * max(v_persona - 0.03, 0.0)
        v *= max(0.0, np.cos(rumbo)) ** 2           # primero girar, luego avanzar
        if d < p.d_minima:
            v = 0.0
        error = max(abs(rumbo) - p.zona_muerta_rumbo, 0.0) * np.sign(rumbo)
        return float(np.clip(v, 0.0, p.v_max)), float(np.clip(p.kp_rumbo * error, -p.w_max, p.w_max))


class Busqueda:
    """LOST: estima hacia qué lado se fue la persona y la busca primero por allá.

    El lado sale, en el momento de la pérdida, de cómo giraba el rumbo hacia ella (de donde se vio por
    última vez a donde predice el Kalman); si eso no dice nada, de por qué lado de la imagen estaba.
    """

    def __init__(self, p: Params):
        self.p = p
        self.reiniciar()

    def reiniciar(self) -> None:
        self.lado = 0.0                 # +1 izquierda, -1 derecha; 0 sin iniciar
        self.seguro = False             # hay evidencia de hacia dónde se fue
        self.centro = 0.0               # rumbo en odom hacia donde se predijo
        self._tramo = 0
        self._giro = 0.0                # yaw acumulado respecto a `centro`, sin envolver
        self._yaw: float | None = None

    def __call__(self, tau: float, t_ns: int, pose, kalman, t_visto: int, distancia: float,
                 rumbo: float) -> tuple[str, float, float]:
        """(modo, v, w) con la persona perdida hace `tau` s en LOST."""
        p = self.p
        if not self.lado:
            self._iniciar(pose, kalman.posicion(t_visto), kalman.posicion(t_visto + int(p.t_avance * 1e9)))
        if tau >= p.t_avance:
            return "buscar", 0.0, self._girar(pose)
        v = 0.0
        if distancia > p.d_avance_min:
            v = p.factor_avance * p.v_max * max(0.0, np.cos(rumbo)) ** 2
        w = p.kp_rumbo * self._hacia(pose, kalman.posicion(t_ns))
        return "avanzar", v, float(np.clip(w, -p.w_buscar, p.w_buscar))

    def _iniciar(self, pose, ultima, prediccion) -> None:
        p = self.p
        self.reiniciar()
        rumbo_ultimo = polar(pose, ultima)[1]
        rumbo_pred = polar(pose, prediccion)[1]
        giro = envolver(rumbo_pred - rumbo_ultimo)
        if abs(giro) > p.umbral_giro:
            self.lado, self.seguro = float(np.sign(giro)), True
        elif abs(rumbo_ultimo) > p.umbral_lado:
            self.lado, self.seguro = float(np.sign(rumbo_ultimo)), True
        else:                           # se tapó de frente: no se sabe
            self.lado = float(np.sign(giro or rumbo_ultimo)) or 1.0
        self.centro = envolver(pose[2] + float(np.clip(rumbo_pred, -np.pi / 2, np.pi / 2)))

    def _hacia(self, pose, prediccion) -> float:
        """Primeros t_avance s: rumbo a girar, un poco más allá de la predicción por el lado de salida."""
        rumbo = polar(pose, prediccion)[1]
        return envolver(rumbo + self.lado * self.p.anticipo) if self.seguro else rumbo

    def _girar(self, pose) -> float:
        """Después: quieto, barre primero `alcance` hacia el lado de salida, vuelve `retorno` hacia el
        otro y luego alterna ±alcance_max. Devuelve w."""
        p = self.p
        if self._yaw is None:
            self._giro = envolver(pose[2] - self.centro)
        else:
            self._giro += envolver(pose[2] - self._yaw)
        self._yaw = pose[2]
        while True:
            if self._tramo == 0:
                objetivo = self.lado * p.alcance
            elif self._tramo == 1:
                objetivo = -self.lado * p.retorno
            else:
                objetivo = self.lado * p.alcance_max * (1 if self._tramo % 2 == 0 else -1)
            if abs(objetivo - self._giro) >= 0.12:
                return float(np.sign(objetivo - self._giro) * p.w_buscar)
            self._tramo += 1


class VigiaEsquina:
    """Confirma tags de esquina (3 cuadros coherentes), fija el primero que esté cerca (el más cercano
    si hay varios) y avisa su posición en odom mientras lo vea."""

    def __init__(self, p: ParamsEsquina, camara: MontajeCamara):
        self.p, self.camara = p, camara
        self.reiniciar()

    def reiniciar(self) -> None:
        self.objetivo: int | None = None          # ID del tag fijado
        self.posicion: np.ndarray | None = None
        self._vistos: dict[int, tuple] = {}       # id -> (cuadros, t, posición, rol)
        self._t_aviso = -10 ** 18

    def __call__(self, t_ns: int, pose, tags) -> dict | None:
        """`tags`: [(id, rol, x_cam, z_cam)]. Devuelve los datos de ESQUINA_VISTA si toca avisar."""
        ahora = []
        for i, rol, x, z in tags:
            if rol not in self.p.roles:
                continue
            pos = a_odom(pose, self.camara.a_base(x, z))
            n, t, previa, _ = self._vistos.get(i, (0, 0, pos, rol))
            if t_ns - t > 500_000_000 or np.linalg.norm(pos - previa) > 0.4:
                n = 0
            if n:
                pos = previa + 0.3 * (pos - previa)
            self._vistos[i] = (n + 1, t_ns, pos, rol)
            ahora.append(i)
        if self.objetivo is None:
            cerca = [(polar(pose, self._vistos[i][2])[0], i) for i in ahora if self._vistos[i][0] >= 3]
            if cerca and min(cerca)[0] <= self.p.activar:
                self.objetivo = min(cerca)[1]
        if self.objetivo is None:
            return None
        if self.objetivo in ahora:
            self.posicion = self._vistos[self.objetivo][2]
            if t_ns - self._t_aviso >= 200_000_000:
                self._t_aviso = t_ns
                return {"rol": self._vistos[self.objetivo][3], "x": round(float(self.posicion[0]), 3),
                        "y": round(float(self.posicion[1]), 3)}
        return None


class VigiaDetras:
    """La persona está detrás: la cámara trasera la ve cerca durante t_detras seguidos."""

    def __init__(self, p: ParamsEsquina):
        self.p = p
        self.reiniciar()

    def reiniciar(self) -> None:
        self._desde: int | None = None
        self._ultimo = 0

    def __call__(self, t_ns: int, distancias) -> bool:
        """`distancias`: [m] a cada tag del pecho visto en este cuadro trasero."""
        if not any(d <= self.p.detras for d in distancias):
            return False
        if self._desde is None or t_ns - self._ultimo > 300_000_000:
            self._desde = t_ns
        self._ultimo = t_ns
        return t_ns - self._desde >= self.p.t_detras * 1e9


class VigiaGuia:
    """GUIDE: posición en odom de la persona que va detrás, con el tag del pecho que ve la C270.
    La más cercana si hay varias; un suavizado leve. Sin tag no inventa: la edad crece."""

    def __init__(self, p: ParamsGuia, camara: MontajeCamara):
        self.p, self.camara = p, camara
        self.reiniciar()

    def reiniciar(self) -> None:
        self.posicion: np.ndarray | None = None
        self.t_visto = 0

    def __call__(self, t_ns: int, pose, tags) -> bool:
        """`tags`: [(x, y, z)] de cámara de los tags del pecho vistos. True si se actualizó."""
        if not tags or pose is None:
            return False
        base = min((self.camara.a_base_3d(*t) for t in tags), key=lambda b: np.hypot(*b))
        pos = a_odom(pose, base)
        if (self.posicion is not None and t_ns - self.t_visto <= self.p.memoria_s * 1e9
                and np.linalg.norm(pos - self.posicion) <= self.p.salto):
            pos = self.posicion + self.p.suavizado * (pos - self.posicion)
        self.posicion, self.t_visto = pos, t_ns
        return True


class Seguidor:
    NUNCA, VISTA, PERDIDA = "NUNCA", "VISTA", "PERDIDA"

    def __init__(self, config: Config | None = None):
        self.config = config or Config()
        self.p = self.config.params
        self.odom = HistorialOdom()
        self.control = ControlSeguir(self.p)
        self.busqueda = Busqueda(self.p)
        self.fusion = FusionPiernas()
        self.esquina = VigiaEsquina(self.config.esquina, self.config.camara)
        self.detras = VigiaDetras(self.config.esquina)
        self.guia = VigiaGuia(self.config.guia, self.config.camara_c270)
        self.reiniciar()

    def reiniciar(self) -> None:
        self.presencia = self.NUNCA
        self.kalman = KalmanPersona(horizonte_s=self.p.t_avance)
        self.ausencia = 0.0
        self._racha: list = []                 # detecciones seguidas para (re)adquirir
        self._rechazos = 0
        self._t_visto = 0
        self._t_prev: int | None = None
        self._reinicios_odom = self.odom.reinicios
        self._v = self._w = 0.0
        self._emitido: dict[str, int] = {}
        self._distancias: deque = deque()
        self._t_lejos = 0.0
        self.lejos = False
        self.busqueda.reiniciar()
        self.fusion.reiniciar()
        self.esquina.reiniciar()
        self.detras.reiniciar()
        self.guia.reiniciar()

    # ------------------------------------------------------------------
    def procesar(self, t_ns: int, medida: dict[int, tuple[float, float]] | None, estado: dict | None,
                 edad_estado: float = 0.0, hay_imagen: bool = True, esquinas=(),
                 trasera=None, guia=None) -> Salida:
        """Un cuadro. `medida` = {id: (x_cam, z_cam)} de los tags de la persona vistos, o None; `estado` = último STATE
        y `edad_estado` los segundos desde que llegó; `hay_imagen` False si el cuadro no es de la
        D415 (no cuenta como ausencia). `esquinas`: [(id, rol, x_cam, z_cam)] vistos por la D415;
        `trasera`: distancias a los tags del pecho si el cuadro es de la C270 en WAIT_PERSON, si no None;
        `guia`: [(x, y, z)] de cámara de esos tags si el cuadro es de la C270 en GUIDE, si no None."""
        if estado is not None:
            self.odom.agregar(estado["odom"])
        if self.odom.reinicios != self._reinicios_odom:
            self.reiniciar()
        dt = 0.0 if self._t_prev is None else min(max((t_ns - self._t_prev) / 1e9, 0.0), DT_MAX)
        self._t_prev = t_ns
        s = Salida()
        fsm = estado["fsm"] if estado is not None and edad_estado <= ESTADO_VIEJO_S else None
        pose_cuadro = self.odom.pose_en(t_ns)
        visto = False
        if hay_imagen and pose_cuadro is not None:
            if not medida:
                self._sin_tag(t_ns, dt, s)
            else:
                puntos = {i: a_odom(pose_cuadro, self.config.camara.a_base(*m)) for i, m in medida.items()}
                distancia = float(np.mean([np.hypot(*m) for m in medida.values()]))
                visto = self._con_tag(t_ns, self.fusion(t_ns, puntos), distancia, s)
        pose = self.odom.ultima()
        nombre = fsm["estado"] if fsm else None

        # Repite el evento si la FSM no concuerda con lo que se ve.
        if self.presencia == self.PERDIDA and nombre == "FOLLOW":
            self._emitir("PERSONA_PERDIDA", t_ns, s)
        elif self.presencia == self.VISTA and nombre == "LOST":
            self._emitir("PERSONA_VISTA", t_ns, s)

        if self.kalman.iniciado and pose is not None:
            pred = self.kalman.posicion(t_ns)
            s.distancia, s.rumbo = polar(pose, pred)
            v = self.kalman.velocidad()
            s.persona = {"x": round(float(pred[0]), 3), "y": round(float(pred[1]), 3),
                         "vx": round(float(v[0]), 3), "vy": round(float(v[1]), 3),
                         "edad": round(max(t_ns - self._t_visto, 0) / 1e9, 3), "rol": ROL,
                         "predicha": not visto}
        self._vigilar_distancia(t_ns, dt, nombre, visto, s)
        self._guiar(t_ns, pose_cuadro, nombre, guia, s)

        objetivo = None                                  # (v, w); None: sin base fiable, parar ya
        activo = fsm is not None and not fsm["congelado"] and nombre in ("FOLLOW", "LOST")
        # La odometría tiene que ser reciente respecto al cuadro.
        if activo and pose_cuadro is not None and s.distancia is not None:
            if self.presencia == self.VISTA:
                s.modo = "seguir"
                direccion = pred - np.array(pose[:2])
                v_persona = float(self.kalman.velocidad() @ direccion / max(np.linalg.norm(direccion), 1e-6))
                objetivo = self.control(s.distancia, s.rumbo, v_persona)
            elif self.presencia == self.PERDIDA:
                tau = float(fsm["t_en_estado"]) if nombre == "LOST" else 0.0
                s.modo, *objetivo = self.busqueda(tau, t_ns, pose, self.kalman, self._t_visto,
                                                  s.distancia, s.rumbo)
        self._vigilar_maniobra(t_ns, pose_cuadro if hay_imagen else None, nombre, esquinas, trasera, s)
        self._rampa(s, objetivo, dt)
        s.presencia, s.lado = self.presencia, self.busqueda.lado
        return s

    # ------------------------------------------------------------------
    def _sin_tag(self, t_ns: int, dt: float, s: Salida) -> None:
        self._racha.clear()
        if self.presencia != self.VISTA:
            return
        self.ausencia += dt
        if self.ausencia >= self.p.t_perdida - 1e-6:
            self.presencia = self.PERDIDA
            self.lejos = False
            self._emitir("PERSONA_PERDIDA", t_ns, s, forzar=True)

    def _con_tag(self, t_ns: int, z: np.ndarray, distancia: float, s: Salida) -> bool:
        """True si la medida se usó para la persona."""
        p = self.p
        if self.presencia == self.VISTA:
            self.ausencia = 0.0
            if not self.kalman.actualizar(t_ns, z, distancia):
                self._rechazos += 1
                if self._rechazos < p.cuadros_confirmar:
                    return False
                self.kalman.iniciar(t_ns, z, distancia)   # insiste en otro sitio: es ahí
            self._rechazos = 0
            self._t_visto = t_ns
            return True
        # Adquisición o recuperación: cuadros seguidos y coherentes entre sí.
        if self._racha and np.linalg.norm(z - self._racha[-1]) > 0.5:
            self._racha.clear()
        self._racha.append(z)
        cerca = (self.presencia == self.PERDIDA and self.kalman.iniciado
                 and np.linalg.norm(z - self.kalman.posicion(t_ns)) < p.d_recuperar)
        if not cerca and len(self._racha) < p.cuadros_confirmar:
            return False
        if not (cerca and self.kalman.actualizar(t_ns, z, distancia)):
            self.kalman.iniciar(t_ns, z, distancia)
        self.presencia = self.VISTA
        self.ausencia, self._rechazos = 0.0, 0
        self.busqueda.reiniciar()
        self._racha.clear()
        self._distancias.clear()
        self._t_visto = t_ns
        self._emitir("PERSONA_VISTA", t_ns, s, forzar=True)
        return True

    def _vigilar_maniobra(self, t_ns: int, pose_cuadro, nombre: str | None, esquinas, trasera,
                          s: Salida) -> None:
        if nombre is None:
            return
        # La persona lleva el robot a la esquina: sin haberla visto nunca no se va a ninguna.
        if nombre not in ("FOLLOW", "LOST", "APPROACH"):
            self.esquina.reiniciar()
        elif pose_cuadro is not None and self.presencia != self.NUNCA:
            datos = self.esquina(t_ns, pose_cuadro, esquinas)
            if datos:
                s.datos["ESQUINA_VISTA"] = datos
                s.eventos.append("ESQUINA_VISTA")
        if nombre != "WAIT_PERSON":
            self.detras.reiniciar()
        elif trasera is not None and self.detras(t_ns, trasera):
            self._emitir("PERSONA_DETRAS", t_ns, s)
        pose = self.odom.ultima()
        if self.esquina.posicion is not None and pose is not None:
            s.esquina = polar(pose, self.esquina.posicion)[0]

    def _guiar(self, t_ns: int, pose_cuadro, nombre: str | None, guia, s: Salida) -> None:
        """En GUIDE la persona que se manda es la de la C270 (la de la D415 ya no se ve)."""
        if nombre != "GUIDE":
            self.guia.reiniciar()
            return
        visto = guia is not None and self.guia(t_ns, pose_cuadro, guia)
        s.persona = None                            # sin haberla visto detrás, que el robot la envejezca
        if self.guia.posicion is not None:
            x, y = self.guia.posicion
            s.persona = {"x": round(float(x), 3), "y": round(float(y), 3), "vx": 0.0, "vy": 0.0,
                         "edad": round(max(t_ns - self.guia.t_visto, 0) / 1e9, 3), "rol": ROL_DETRAS,
                         "predicha": not visto}

    def _vigilar_distancia(self, t_ns: int, dt: float, nombre: str | None, visto: bool, s: Salida) -> None:
        """PERSONA_LEJOS: más de 1.2 m y creciendo (o más de 1.5 m). PERSONA_CERCA al volver."""
        p = self.p
        if self.presencia != self.VISTA or s.distancia is None or nombre != "FOLLOW":
            self._distancias.clear()
            self._t_lejos = 0.0
            return
        if not visto:
            return
        self._distancias.append((t_ns, s.distancia))
        while t_ns - self._distancias[0][0] > 800_000_000:
            self._distancias.popleft()
        t0, d0 = self._distancias[0]
        creciendo = t_ns - t0 >= 400_000_000 and s.distancia - d0 > 0.03
        if (s.distancia > p.d_aviso and creciendo) or s.distancia > p.d_maxima:
            self._t_lejos += dt
        else:
            self._t_lejos = 0.0
        if self._t_lejos >= 0.2:
            self.lejos = True
            self._emitir("PERSONA_LEJOS", t_ns, s, cada=1.0)
        elif self.lejos and s.distancia < p.d_cerca:
            self.lejos = False
            self._emitir("PERSONA_CERCA", t_ns, s, forzar=True)

    def _emitir(self, evento: str, t_ns: int, s: Salida, cada: float = 0.25, forzar: bool = False) -> None:
        if forzar or t_ns - self._emitido.get(evento, -10 ** 18) >= cada * 1e9:
            self._emitido[evento] = t_ns
            if evento not in s.eventos:
                s.eventos.append(evento)

    def _rampa(self, s: Salida, objetivo, dt: float) -> None:
        p = self.p
        if objetivo is None:            # sin estado fiable o nada que hacer: parar ya
            self._v = self._w = 0.0
        else:
            v, w = objetivo
            self._v += float(np.clip(v - self._v, -p.frenado_v * dt, p.acel_v * dt))
            self._w += float(np.clip(w - self._w, -p.acel_w * dt, p.acel_w * dt))
        s.vx = float(np.clip(self._v, 0.0, p.v_max))
        s.w = float(np.clip(self._w, -p.w_max, p.w_max))
