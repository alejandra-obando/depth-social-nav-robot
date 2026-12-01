"""VFH+ en Python puro (adaptado de src/navigation/navigation/vfh.py, sin numpy: core/ no lo importa).

Histograma polar de obstáculos en base_link: cada punto se agranda con el radio del robot más un
margen, así un sector libre significa que cabe el robot entero. Un sector se bloquea con histéresis
(dos umbrales) y la dirección sale de un costo que prefiere el objetivo, el rumbo actual y la
elección previa. La entrada son puntos (x, y) en base_link, p. ej. los centros de las celdas ocupadas.
"""
from __future__ import annotations

import math


def _dif(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class VFH:
    """
    n_sectores    sectores del histograma (72 -> 5° cada uno).
    radio         radio [m] del círculo que contiene al robot (huella ±0.153, frente 0.163).
    margen        holgura extra por obstáculo [m].
    d_max         obstáculos más lejos que esto se ignoran [m].
    d_bloqueo/d_libre   un sector se bloquea con un obstáculo agrandado más cerca de d_bloqueo y se
                  libera más allá de d_libre [m].
    ancho         un valle de al menos `ancho` sectores es "ancho": se apunta `ancho // 2` sectores
                  dentro de su borde, no a su centro.
    mu            pesos del costo (objetivo, rumbo actual, dirección previa).
    d_parada/d_lenta    factor de velocidad 0 si la dirección elegida tiene un obstáculo más cerca de
                  d_parada y 1 más allá de d_lenta [m].
    """

    def __init__(self, n_sectores: int = 72, radio: float = 0.163, margen: float = 0.10,
                 d_max: float = 1.6, d_bloqueo: float = 0.55, d_libre: float = 0.7, ancho: int = 16,
                 mu: tuple[float, float, float] = (5.0, 2.0, 2.0), d_parada: float = 0.28,
                 d_lenta: float = 0.8):
        self.n = n_sectores
        self.res = 2 * math.pi / n_sectores
        self.centros = [-math.pi + (i + 0.5) * self.res for i in range(n_sectores)]
        self.r_enl = radio + margen
        self.d_max, self.d_bloqueo, self.d_libre, self.ancho = d_max, d_bloqueo, d_libre, ancho
        self.mu, self.d_parada, self.d_lenta = mu, d_parada, d_lenta
        self.reiniciar()

    def reiniciar(self) -> None:
        self.bloqueado = [False] * self.n
        self.previa = 0.0

    def _sector(self, a: float) -> int:
        return int(math.floor((math.atan2(math.sin(a), math.cos(a)) + math.pi) / self.res)) % self.n

    def histograma(self, puntos) -> list[float]:
        """Por sector: distancia del centro del robot al obstáculo más cercano cuyo círculo agrandado lo cubre."""
        libre = [math.inf] * self.n
        for x, y in puntos:
            d = math.hypot(x, y)
            if d >= self.d_max:
                continue
            a = math.atan2(y, x)
            h = math.asin(min(1.0, self.r_enl / max(d, 1e-3)))
            lo = int(math.floor((a - h + math.pi) / self.res))
            hi = int(math.floor((a + h + math.pi) / self.res))
            for k in range(lo, hi + 1):
                k %= self.n
                if d < libre[k]:
                    libre[k] = d
        return libre

    def __call__(self, puntos, objetivo: float) -> tuple[float | None, float]:
        """`objetivo`: dirección deseada en base_link [rad]. Devuelve (dirección [rad], factor de
        velocidad en [0, 1]); la dirección es None si todos los sectores están bloqueados."""
        self.holgura = hol = self.histograma(puntos)
        self.bloqueado = [True if d < self.d_bloqueo else False if d > self.d_libre else b
                          for d, b in zip(hol, self.bloqueado)]
        libres = [not b for b in self.bloqueado]
        if not any(libres):
            return None, 0.0
        direccion = objetivo if all(libres) else self._elegir(libres, objetivo)
        k = self._sector(direccion)
        cerca = min(hol[(k + o) % self.n] for o in (-1, 0, 1))
        velocidad = min(max((cerca - self.d_parada) / (self.d_lenta - self.d_parada), 0.0), 1.0)
        self.previa = direccion
        return direccion, velocidad

    def _elegir(self, libres: list[bool], objetivo: float) -> float:
        n = self.n
        inicio = libres.index(False)            # el índice 0 rotado es un sector bloqueado: los valles no dan la vuelta
        f = libres[inicio:] + libres[:inicio]
        candidatos = []
        i = 0
        while i < n:
            if not f[i]:
                i += 1
                continue
            j = i
            while j + 1 < n and f[j + 1]:
                j += 1
            lo, hi, ancho = (i + inicio) % n, (j + inicio) % n, j - i + 1
            if ancho >= self.ancho:
                m = self.ancho // 2
                candidatos += [self.centros[(lo + m) % n], self.centros[(hi - m) % n]]
                if i + m <= (self._sector(objetivo) - inicio) % n <= j - m:
                    candidatos.append(objetivo)     # el objetivo cae dentro del valle
            else:
                candidatos.append(self.centros[(lo + ancho // 2) % n])
            i = j + 1
        mu = self.mu
        return min(candidatos, key=lambda c: mu[0] * _dif(c, objetivo) + mu[1] * _dif(c, 0.0)
                   + mu[2] * _dif(c, self.previa))
