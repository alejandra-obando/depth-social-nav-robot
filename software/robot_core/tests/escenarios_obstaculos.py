"""Full diagonal (phase 1 + phase 2) with several static obstacles, on the kinematic world of
test_core_integracion.  The person walks ahead around the obstacles in phase 1 and behind the robot
in phase 2.  Run as a script to print metrics and save one trajectory plot per scenario:

    cd software && pc/.venv/bin/python -m robot_core.tests.escenarios_obstaculos [out_dir]
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field

from robot_core.core.estado import Estado
from robot_core.tests import test_core_integracion as integ
from robot_core.tests.test_core_integracion import DT, Mundo

HUELLA = 0.153                      # robot half width [m]
VEL_PERSONA = 0.35                  # [m/s]
DETECCION_ESQUINA = 1.8             # the PC announces the corner tag closer than this [m]


@dataclass
class Transeunte:
    """Someone who walks across the room, back and forth between `a` and `b` (not the followed person).
    Like a real person: stops if the robot is closer than `cerca`, and turns back after `paciencia` s."""
    a: tuple
    b: tuple
    vel: float = 0.8                # [m/s]
    fases: tuple = ("ida", "vuelta")    # when it walks: phase 1 (FOLLOW/LOST/APPROACH) and/or phase 2
    desfase: float = 0.0            # [0, 1): where on a -> b it starts
    quieto_en: tuple | None = None  # (x, y, segundos): stops there once, that long (stands in front)
    cerca: float = 0.45
    paciencia: float = 3.0
    arranque: float | None = None   # waits at `a` until the robot is this close to the middle of a-b:
                                    # then it crosses right in front of the robot
    una_vez: bool = False           # crosses once and stays at `b` (does not come back)

    def __post_init__(self):
        self.pos = (self.a[0] + (self.b[0] - self.a[0]) * self.desfase,
                    self.a[1] + (self.b[1] - self.a[1]) * self.desfase)
        self.meta, self.esperando, self.quieto = self.b, 0.0, None

    def paso(self, robot, fase):
        if fase not in self.fases:
            return
        if self.arranque is not None:
            mx, my = (self.a[0] + self.b[0]) / 2, (self.a[1] + self.b[1]) / 2
            if math.hypot(robot[0] - mx, robot[1] - my) > self.arranque:
                return
            self.arranque = None
        if self.quieto is not None:                         # standing still on purpose
            self.quieto -= DT
            if self.quieto > 0:
                return
            self.quieto_en, self.quieto = None, None
        dx, dy = self.meta[0] - self.pos[0], self.meta[1] - self.pos[1]
        d = math.hypot(dx, dy)
        paso = self.vel * DT
        nxt = (self.meta if d <= paso else (self.pos[0] + dx / d * paso, self.pos[1] + dy / d * paso))
        if math.hypot(nxt[0] - robot[0], nxt[1] - robot[1]) < self.cerca:
            self.esperando += DT                            # does not walk into the robot
            if self.esperando >= self.paciencia:
                self.meta, self.esperando = (self.a if self.meta == self.b else self.b), 0.0
            return
        self.esperando = 0.0
        if self.quieto_en and math.hypot(nxt[0] - self.quieto_en[0], nxt[1] - self.quieto_en[1]) <= paso:
            self.pos, self.quieto = (self.quieto_en[0], self.quieto_en[1]), self.quieto_en[2]
            return
        self.pos = nxt
        if d <= paso:
            if self.una_vez:
                self.fases = ()
            self.meta = self.a if self.meta == self.b else self.b


@dataclass
class Escenario:
    nombre: str
    objetos: list                   # column centres (x, y), radius `radio`
    camino: list                    # phase 1 waypoints of the person, the last one is beside the corner
    esquina: tuple = (8.0, 0.0)
    radio: float = 0.18             # 25 x 25 cm box ~ circumscribed circle
    nuevos_en_vuelta: list = field(default_factory=list)   # appear when GUIDE starts
    transeuntes: list = field(default_factory=list)        # people walking across (Transeunte)


class MundoDiagonal(Mundo):
    def __init__(self, esc: Escenario):
        super().__init__(objetos=esc.objetos, esquina=None, persona=(0.9, 0.0))
        self.esc, self.camino = esc, list(esc.camino)
        self.seguir = self.sigue_atras = self.detras = True
        self.esquina_vista = False
        self.persona_hist = []
        self.vuelta_lista = False
        self.i_vuelta = None            # hist index where the new boxes appear
        self.fijos = list(esc.objetos)  # boxes; people walking are added to the scan on every step
        self.trans = [dataclasses.replace(t) for t in esc.transeuntes]
        self.trans_hist = []            # positions of the people walking, per step
        self.tapado = 0                 # steps with the followed person's tag hidden by someone

    def _caminar(self):
        if not self.camino or self.persona is None:
            return
        d_robot = math.hypot(self.persona[0] - self.x, self.persona[1] - self.y)
        if d_robot > 1.2:                                   # the person waits for the robot
            return
        tx, ty = self.camino[0]
        dx, dy = tx - self.persona[0], ty - self.persona[1]
        d = math.hypot(dx, dy)
        paso = VEL_PERSONA * DT
        if d <= paso:
            self.persona = (tx, ty)
            self.camino.pop(0)
        else:
            self.persona = (self.persona[0] + dx / d * paso, self.persona[1] + dy / d * paso)

    def paso(self):
        estado = self.n.estado.fsm.estado
        if estado in (Estado.FOLLOW, Estado.LOST):
            self._caminar()
        if not self.esquina_vista and math.hypot(self.esc.esquina[0] - self.x,
                                                 self.esc.esquina[1] - self.y) < DETECCION_ESQUINA:
            self.esquina_vista = True
        self.esquina = self.esc.esquina if self.esquina_vista else None
        if estado == Estado.GUIDE and not self.vuelta_lista:
            self.fijos = self.fijos + list(self.esc.nuevos_en_vuelta)
            self.vuelta_lista = True
            self.i_vuelta = len(self.hist)
        fase = "ida" if estado in (Estado.FOLLOW, Estado.LOST, Estado.APPROACH, Estado.BLOQUEADO_DINAMICO) \
            and not self.vuelta_lista else "vuelta"
        for t in self.trans:
            t.paso((self.x, self.y), fase)
        self.objetos = self.fijos + [t.pos for t in self.trans]
        self.trans_hist.append([t.pos for t in self.trans])
        # someone between the robot and the person hides the tag from the front camera
        if self.persona is not None and any(_entre((self.x, self.y), self.persona, t.pos) for t in self.trans):
            self.edad_persona += DT
            self.tapado += 1
        else:
            self.edad_persona = 0.05
        e = super().paso()
        self.persona_hist.append(self.persona)
        return e


def _entre(a, b, q, ancho=0.25):
    """q is on the segment a-b (closer than `ancho` to it, not at the ends)."""
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    if L2 < 1e-6:
        return False
    k = ((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / L2
    return 0.05 < k < 0.95 and math.hypot(a[0] + k * vx - q[0], a[1] + k * vy - q[1]) < ancho


def correr(esc: Escenario, limite: float = 600.0, plan: bool = True) -> tuple[MundoDiagonal, dict]:
    integ.RADIO_OBJ = esc.radio
    m = MundoDiagonal(esc)
    m.n.navegacion.g = dataclasses.replace(m.n.navegacion.g, plan_en_guia=plan)
    error = None
    try:
        m.hasta(Estado.DONE, limite)
    except AssertionError as exc:
        error = str(exc)
    finally:
        integ.RADIO_OBJ = 0.15
    choque = esc.radio + HUELLA
    def presentes(i):                                       # new boxes only exist from GUIDE on
        nuevos = m.i_vuelta is None or i < m.i_vuelta
        return [o for o in m.fijos if not (nuevos and o in esc.nuevos_en_vuelta)]
    dist = [min((math.hypot(h[5] - ox, h[6] - oy) for ox, oy in presentes(i)), default=9.9) - choque
            for i, h in enumerate(m.hist)]
    sep = [math.hypot(h[5] - p[0], h[6] - p[1]) for h, p in zip(m.hist, m.persona_hist) if p]
    fase = {}
    for h in m.hist:
        fase[h[0].name] = fase.get(h[0].name, 0) + DT
    r = {
        "termino": error is None,
        "error": error,
        "estado_final": m.n.estado.fsm.estado.name,
        "tiempo_s": round(len(m.hist) * DT, 1),
        "holgura_min_cm": round(100 * min(dist), 1),
        "choques": sum(1 for d in dist if d < 0),
        "dist_persona_max_m": round(max(sep), 2) if sep else None,
        "error_llegada_m": round(math.hypot(m.x, m.y), 2),
        "permiso": m.voces.count("permiso"),
        "bloqueado_s": round(sum(DT for h in m.hist if h[0] == Estado.BLOQUEADO_DINAMICO), 1),
        "tag_tapado_s": round(m.tapado * DT, 1),
        "override_s": round(sum(DT for h in m.hist if h[3] == "OVERRIDE"), 1),
        "segundos_por_estado": {k: round(v, 1) for k, v in fase.items()},
        "voces": m.voces,
    }
    if m.trans:                                             # people walking: robot footprint vs person
        dp = [min(math.hypot(h[5] - px, h[6] - py) for px, py in tp) - (esc.radio + HUELLA)
              for h, tp in zip(m.hist, m.trans_hist)]
        r["holgura_personas_min_cm"] = round(100 * min(dp), 1)
        r["choques_personas"] = sum(1 for d in dp if d < 0)
    # solo la vuelta (GUIDE)
    ruta = m.n.navegacion.ruta
    g = [(i, h) for i, h in enumerate(m.hist) if h[0] == Estado.GUIDE]
    if g:
        r["vuelta_s"] = round(len(g) * DT, 1)
        r["vuelta_girando_quieto_s"] = round(sum(DT for _, h in g if abs(h[2]) > 0.3 and h[1] < 0.02), 1)
        r["vuelta_desvio_max_m"] = round(max(min(math.hypot(h[5] - a, h[6] - b) for a, b in ruta) for _, h in g), 2)
        r["vuelta_holgura_min_cm"] = round(100 * min(dist[i] for i, _ in g), 1)
    return m, r


ESCENARIOS = [
    Escenario("slalom_3", objetos=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
              camino=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)]),
    Escenario("pasillo_80cm", objetos=[(3.0, 0.58), (3.0, -0.58), (5.0, 0.0)],
              camino=[(3.0, 0.0), (4.2, 0.0), (5.0, 0.7), (6.0, 0.4), (7.0, 0.0), (7.4, 0.8)]),
    Escenario("muro_3_cajas", objetos=[(3.5, -0.25), (3.5, 0.0), (3.5, 0.25)],
              camino=[(3.0, 0.0), (3.5, 0.85), (4.2, 0.4), (7.0, 0.0), (7.4, 0.8)]),
    Escenario("nueve_pilas", objetos=[(1.8, 0.5), (2.4, -0.4), (3.3, 0.2), (4.0, -0.6), (4.6, 0.6),
                                      (5.3, -0.1), (6.0, 0.7), (6.3, -0.6), (1.5, -1.0)],
              camino=[(1.9, -0.05), (2.9, -0.2), (3.7, -0.15), (4.3, 0.0), (5.0, 0.35), (5.8, 0.25),
                      (7.0, 0.0), (7.4, 0.8)]),
    Escenario("vuelta_muro_con_hueco_estrecho", objetos=[],
              camino=[(2.0, 0.0), (5.0, 0.0), (7.0, 0.0), (7.4, 0.8)],
              nuevos_en_vuelta=[(4.0, -0.35), (4.0, 0.0), (4.0, 0.35), (4.0, 1.26)]),
    Escenario("slalom_y_caja_nueva_en_vuelta", objetos=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
              camino=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)],
              nuevos_en_vuelta=[(4.7, 0.05)]),
]

_SLALOM = dict(objetos=[(2.0, 0.25), (3.8, -0.25), (5.6, 0.25)],
               camino=[(2.0, -0.55), (3.8, 0.55), (5.6, -0.55), (7.0, 0.0), (7.4, 0.8)])

# Phase 1 + 2 with people walking across the diagonal (the exam has 2 or 3).
ESCENARIOS_PERSONAS = [
    Escenario("persona_cruza_delante_en_la_ida", **_SLALOM,
              transeuntes=[Transeunte((2.9, -1.2), (2.9, 2.5), fases=("ida",), arranque=1.3)]),
    Escenario("persona_cruza_delante_en_la_vuelta", **_SLALOM,
              transeuntes=[Transeunte((4.7, 1.0), (4.7, -2.5), fases=("vuelta",), arranque=1.0)]),
    Escenario("persona_pasa_por_el_lado", **_SLALOM,
              transeuntes=[Transeunte((2.9, -2.5), (2.9, 2.5), fases=("ida",))]),
    Escenario("persona_se_para_delante_12s", **_SLALOM,
              transeuntes=[Transeunte((2.9, -2.5), (2.9, 2.5), fases=("ida",), quieto_en=(2.9, -0.2, 12.0))]),
    Escenario("tres_personas_ida_y_vuelta", **_SLALOM,
              transeuntes=[Transeunte((2.9, -2.5), (2.9, 2.5), vel=0.7),
                           Transeunte((4.7, 2.5), (4.7, -2.5), vel=0.9, desfase=0.5),
                           Transeunte((6.5, -2.5), (6.5, 2.5), vel=0.8, desfase=0.3)]),
]


def dibujar(m: MundoDiagonal, r: dict, ruta: str) -> None:
    import cv2
    import numpy as np
    esc, k, ox, oy = m.esc, 90, 60, 250
    img = np.full((500, 900, 3), 255, np.uint8)
    px = lambda x, y: (int(ox + k * x), int(oy - k * y))
    for x in range(0, 9):
        cv2.line(img, px(x, -2.5), px(x, 2.5), (235, 235, 235), 1)
    for cx, cy in m.objetos:
        nuevo = (cx, cy) in esc.nuevos_en_vuelta
        cv2.circle(img, px(cx, cy), int(k * esc.radio), (0, 0, 200) if nuevo else (80, 80, 80), -1)
    for h, p in zip(m.hist, m.persona_hist):
        guide = h[0] in (Estado.GUIDE, Estado.WAIT_PERSON, Estado.DONE, Estado.TURN_AROUND)
        cv2.circle(img, px(h[5], h[6]), 1, (200, 120, 0) if guide else (0, 140, 0), -1)
        if p and not guide:
            cv2.circle(img, px(*p), 1, (180, 180, 255), -1)
    for tp in m.trans_hist[::10]:
        for p in tp:
            cv2.circle(img, px(*p), 1, (0, 140, 255), -1)
    cv2.drawMarker(img, px(*esc.esquina), (0, 0, 0), cv2.MARKER_TILTED_CROSS, 14, 2)
    cv2.drawMarker(img, px(0, 0), (0, 0, 0), cv2.MARKER_SQUARE, 12, 2)
    txt = (f"{esc.nombre}  {'DONE' if r['termino'] else 'NO TERMINO: ' + r['estado_final']}  "
           f"{r['tiempo_s']} s  holgura {r['holgura_min_cm']} cm  persona max {r['dist_persona_max_m']} m")
    cv2.putText(img, txt, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.putText(img, "verde: ida   azul: vuelta   rosa: persona seguida   naranja: personas cruzando   rojo: caja nueva",
                (10, 485), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1)
    cv2.imwrite(ruta, img)


if __name__ == "__main__":
    import os
    import sys
    out = sys.argv[1] if len(sys.argv) > 1 else None
    plan = "--sin-plan" not in sys.argv
    lista = ESCENARIOS_PERSONAS if "--personas" in sys.argv else ESCENARIOS
    out = out if out and not out.startswith("--") else None
    for esc in lista:
        m, r = correr(esc, plan=plan)
        voces = r.pop("voces")
        print(f"\n== {esc.nombre}")
        for kk, v in r.items():
            print(f"   {kk}: {v}")
        print(f"   voces: {voces}")
        if out:
            os.makedirs(out, exist_ok=True)
            dibujar(m, r, os.path.join(out, f"{esc.nombre}.png"))
