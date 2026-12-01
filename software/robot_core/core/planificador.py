"""Mapa de toda la diagonal y camino de vuelta al inicio (GUIDE). Python puro.

  MapaGlobal   lo que la grilla local (navegacion_social) da por ESTATICO se guarda aquí en el marco odom
               y no se borra al salir de la ventana de 4 x 4 m: en la vuelta el robot conoce los
               obstáculos de la ida. Cada celda tiene un puntaje: +1 por scan en que es estática, -1 por
               scan en que un rayo la ve libre (una maleta que se quitó acaba desapareciendo). Las celdas
               vistas libres alguna vez (o pisadas por el robot) se recuerdan como conocidas.
  planear      iteración de valor (A*: Dijkstra desde el inicio hasta el robot, guiado por la distancia en
               línea recta) sobre una grilla de costos:
               cada celda cuesta su largo por
                 1 + k_desconocida (nunca vista libre: prefiere por donde ya pasó)
                   + k_ruta * distancia a la ruta de ida (no se aleja de la diagonal)
                   + k_holgura * cercanía a un obstáculo (prefiere los huecos anchos)
               y está prohibida a menos de `radio` de un obstáculo (el robot no cabe).
               Devuelve el camino [(x, y)] del robot al inicio, en odom.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

Celda = tuple[int, int]
VECINOS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
           (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


@dataclass(frozen=True)
class ParamsPlan:
    celda: float = 0.10             # [m] igual que la grilla local
    radio: float = 0.163 + 0.06     # [m] radio del robot + margen: más cerca de un obstáculo, prohibido
    holgura: float = 0.35           # [m] más allá de `radio`, la cercanía cuesta hasta aquí
    k_holgura: float = 4.0
    k_ruta: float = 2.0             # por metro de distancia a la ruta de ida
    ruta_max: float = 1.5           # [m] la distancia a la ruta se satura aquí
    k_desconocida: float = 1.0
    margen_caja: float = 1.5        # [m] alrededor de la ruta y del robot: zona donde se planea
    escape: float = 0.35            # [m] cerca del robot y del inicio, a menos de `radio` de un obstáculo no
    k_escape: float = 20.0          # está prohibido sino que cuesta esto: si quedó pegado a algo, sale
    puntaje_max: int = 5            # tope del puntaje de una celda ocupada
    puntaje_ocupada: int = 2        # desde aquí la celda es obstáculo para planear


class MapaGlobal:
    def __init__(self, p: ParamsPlan = ParamsPlan()):
        self.p = p
        self.puntaje: dict[Celda, int] = {}
        self.conocidas: set[Celda] = set()
        self._cache: dict = {}                     # campos de distancias: se recalculan solo si cambian
                                                   # los obstáculos o la ruta (en la Pi es lo lento)

    def integrar(self, estaticas, libres_ahora, robot_xy: tuple[float, float] | None = None) -> None:
        """Un scan: `estaticas` = celdas ESTATICAS de la grilla local, `libres_ahora` = celdas que un
        rayo de este scan vio libres."""
        pm = self.p.puntaje_max
        for c in estaticas:
            self.puntaje[c] = min(self.puntaje.get(c, 0) + 1, pm)
        for c in libres_ahora:
            self.conocidas.add(c)
            s = self.puntaje.get(c)
            if s is not None:
                if s <= 1:
                    del self.puntaje[c]
                else:
                    self.puntaje[c] = s - 1
        if robot_xy is not None:                   # donde estuvo el robot está libre
            r = self.p.celda
            ix, iy = math.floor(robot_xy[0] / r), math.floor(robot_xy[1] / r)
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    self.conocidas.add((ix + i, iy + j))

    def foto(self) -> MapaGlobal:
        """Copia para planear en otro hilo mientras el tick sigue integrando scans (comparte el caché:
        solo lo escribe el hilo que planea)."""
        m = MapaGlobal.__new__(MapaGlobal)
        m.p, m._cache = self.p, self._cache
        m.puntaje, m.conocidas = dict(self.puntaje), set(self.conocidas)
        return m

    def ocupadas(self) -> set[Celda]:
        return {c for c, s in self.puntaje.items() if s >= self.p.puntaje_ocupada}

    def celda(self, x: float, y: float) -> Celda:
        return math.floor(x / self.p.celda), math.floor(y / self.p.celda)

    def centro(self, c: Celda) -> tuple[float, float]:
        return (c[0] + .5) * self.p.celda, (c[1] + .5) * self.p.celda


def _frente_de_onda(fuentes, limite: float, caja, bloqueadas=frozenset()) -> dict[Celda, float]:
    """Distancia [celdas] de cada celda de la caja a la fuente más cercana, hasta `limite`."""
    (x0, y0, x1, y1) = caja
    d = {c: 0.0 for c in fuentes}
    cola = [(0.0, c) for c in d]
    heapq.heapify(cola)
    while cola:
        dc, c = heapq.heappop(cola)
        if dc > d.get(c, math.inf):
            continue
        for dx, dy, w in VECINOS:
            n = (c[0] + dx, c[1] + dy)
            nd = dc + w
            if nd > limite or not (x0 <= n[0] <= x1 and y0 <= n[1] <= y1) or n in bloqueadas:
                continue
            if nd < d.get(n, math.inf):
                d[n] = nd
                heapq.heappush(cola, (nd, n))
    return d


def _celdas_de_ruta(mapa: MapaGlobal, ruta) -> set[Celda]:
    out = set()
    paso = mapa.p.celda / 2
    for (ax, ay), (bx, by) in zip(ruta, ruta[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / paso))
        for k in range(n + 1):
            out.add(mapa.celda(ax + (bx - ax) * k / n, ay + (by - ay) * k / n))
    if len(ruta) == 1:
        out.add(mapa.celda(*ruta[0]))
    return out


def diagnostico(mapa: MapaGlobal, robot, inicio) -> str:
    """Para el registro cuando no hay camino: obstáculos en el mapa y qué tan cerca están del robot y del inicio."""
    ocup = mapa.ocupadas()
    def libre(q):
        c = mapa.celda(*q)
        return min((math.hypot(c[0] - o[0], c[1] - o[1]) * mapa.p.celda for o in ocup), default=math.inf)
    return (f"robot=({robot[0]:.2f},{robot[1]:.2f}) inicio=({inicio[0]:.2f},{inicio[1]:.2f}) "
            f"celdas_ocupadas={len(ocup)} obstaculo_mas_cercano: al robot {libre(robot):.2f} m, "
            f"al inicio {libre(inicio):.2f} m (radio {mapa.p.radio:.2f} m)")


def planear(mapa: MapaGlobal, robot: tuple[float, float], inicio: tuple[float, float], ruta,
            extra_ocupadas=()) -> list[tuple[float, float]] | None:
    """Camino [(x, y)] de `robot` a `inicio` (centros de celda, el último es `inicio`), o None si no hay."""
    p, r = mapa.p, mapa.p.celda
    puntos = list(ruta) + [robot, inicio]
    m = p.margen_caja
    caja = (math.floor((min(q[0] for q in puntos) - m) / r), math.floor((min(q[1] for q in puntos) - m) / r),
            math.floor((max(q[0] for q in puntos) + m) / r), math.floor((max(q[1] for q in puntos) + m) / r))
    ocup = mapa.ocupadas() | set(extra_ocupadas)
    ocup = frozenset(c for c in ocup if caja[0] <= c[0] <= caja[2] and caja[1] <= c[1] <= caja[3])
    cache = mapa._cache
    clave = (ocup, caja)
    if cache.get("obs", (None,))[0] != clave:
        cache["obs"] = (clave, _frente_de_onda(ocup, (p.radio + p.holgura) / r, caja))
    d_obs = cache["obs"][1]
    clave = (tuple(map(tuple, ruta)), caja)
    if cache.get("ruta", (None,))[0] != clave:
        cache["ruta"] = (clave, _frente_de_onda(_celdas_de_ruta(mapa, ruta), p.ruta_max / r, caja))
    d_ruta = cache["ruta"][1]
    rad = p.radio / r
    origen, meta = mapa.celda(*robot), mapa.celda(*inicio)
    conocidas, memo = mapa.conocidas, {}
    sin_costo = object()

    esc = p.escape / r

    def cerca(c: Celda) -> bool:
        return math.hypot(c[0] - origen[0], c[1] - origen[1]) <= esc or \
            math.hypot(c[0] - meta[0], c[1] - meta[1]) <= esc

    def costo(c: Celda) -> float | None:            # cada celda se calcula una sola vez por plan
        k = memo.get(c, sin_costo)
        if k is not sin_costo:
            return k
        do = d_obs.get(c, math.inf)
        if do < rad and c not in (origen, meta) and (c in ocup or not cerca(c)):
            k = None                                # una celda ocupada nunca se pisa
        else:
            k = 1.0 + (p.k_escape if do < rad else 0.0)
            if c not in conocidas:
                k += p.k_desconocida
            k += p.k_ruta * min(d_ruta.get(c, math.inf) * r, p.ruta_max)
            if do < rad + p.holgura / r:
                k += p.k_holgura * (rad + p.holgura / r - do) / (p.holgura / r)
        memo[c] = k
        return k

    # Dijkstra desde la meta: valor = costo para llegar al inicio (iteración de valor sobre la grilla)
    # A*: la cola se ordena por valor + distancia en línea recta al robot (cada celda cuesta al menos 1 por
    # su largo, así que nunca sobreestima y el camino es el mismo que sin ella, explorando mucho menos)
    ox, oy = origen
    h = lambda c: math.hypot(c[0] - ox, c[1] - oy)
    valor = {meta: 0.0}
    sig: dict[Celda, Celda] = {}
    cola = [(h(meta), 0.0, meta)]
    while cola:
        _, v, c = heapq.heappop(cola)
        if c == origen:
            break
        if v > valor.get(c, math.inf):
            continue
        kc = costo(c)
        if kc is None:
            continue
        for dx, dy, w in VECINOS:
            n = (c[0] + dx, c[1] + dy)
            if not (caja[0] <= n[0] <= caja[2] and caja[1] <= n[1] <= caja[3]):
                continue
            if dx and dy and ((c[0] + dx, c[1]) in ocup or (c[0], c[1] + dy) in ocup):
                continue                            # sin cortar esquinas de un obstáculo
            kn = costo(n)
            if kn is None:
                continue
            nv = v + w * (kc + kn) / 2
            if nv < valor.get(n, math.inf):
                valor[n] = nv
                sig[n] = c
                heapq.heappush(cola, (nv + h(n), nv, n))
    if origen not in valor:
        return None
    camino, c = [], origen
    while c != meta:
        c = sig[c]
        camino.append(mapa.centro(c))
    camino[-1:] = [tuple(inicio)]
    return camino
