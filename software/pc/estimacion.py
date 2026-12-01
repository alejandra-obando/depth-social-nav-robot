"""Geometría y filtros del seguimiento (docs/arquitectura_v2.md §8). Solo numpy, sin E/S.

Marcos: `odom` (fijo), `base_link` (x adelante, y izquierda) y cámara (x derecha, z al frente).
Tiempos: CLOCK_MONOTONIC de la Pi en nanosegundos.
"""
from __future__ import annotations

import bisect
from dataclasses import dataclass

import numpy as np


def envolver(a: float) -> float:
    """Ángulo en (-pi, pi]."""
    return float(np.arctan2(np.sin(a), np.cos(a)))


def a_odom(pose, p) -> np.ndarray:
    """Punto (x, y) en base_link -> odom, con el robot en pose = (x, y, yaw)."""
    px, py, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([px + c * p[0] - s * p[1], py + s * p[0] + c * p[1]])


def a_robot(pose, p) -> np.ndarray:
    """Punto (x, y) en odom -> base_link."""
    px, py, yaw = pose
    dx, dy = p[0] - px, p[1] - py
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([c * dx + s * dy, -s * dx + c * dy])


def polar(pose, p) -> tuple[float, float]:
    """(distancia [m], rumbo [rad], + izquierda) de un punto en odom visto desde el robot."""
    r = a_robot(pose, p)
    return float(np.hypot(*r)), float(np.arctan2(r[1], r[0]))


@dataclass(frozen=True)
class MontajeCamara:
    """Pose de la cámara en base_link: posición [m], yaw (+ izquierda) y pitch (+ arriba) [rad]."""
    x: float = 0.163
    y: float = 0.0
    yaw: float = 0.0
    pitch: float = 0.007
    escala: float = 1.0         # corrige la distancia estimada (solo `a_base_3d`)

    def a_camara(self, p_base) -> tuple[float, float]:
        """Inversa de `a_base`: (x, y) en base_link -> (x_cam, z_cam)."""
        dx, dy = p_base[0] - self.x, p_base[1] - self.y
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return float(s * dx - c * dy), float((c * dx + s * dy) / np.cos(self.pitch))

    def a_base(self, x_cam: float, z_cam: float) -> np.ndarray:
        """Detección (x lateral + derecha, z profundidad) -> (x, y) en base_link, sobre el plano."""
        frente, izq = z_cam * np.cos(self.pitch), -x_cam
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return np.array([self.x + c * frente - s * izq, self.y + s * frente + c * izq])

    def a_base_3d(self, x_cam: float, y_cam: float, z_cam: float) -> np.ndarray:
        """Detección (x derecha, y abajo, z profundidad) -> (x, y) en base_link sobre el plano, con la
        cámara inclinada: para una cámara que mira hacia arriba y un tag a otra altura (la trasera)."""
        x_cam, y_cam, z_cam = x_cam * self.escala, y_cam * self.escala, z_cam * self.escala
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        cp, sp = np.cos(self.pitch), np.sin(self.pitch)
        derecha = np.array([s, -c])                  # horizontal
        arriba = np.array([-sp * c, -sp * s])        # componente horizontal del eje "arriba" de la imagen
        mira = np.array([cp * c, cp * s])
        return np.array([self.x, self.y]) + x_cam * derecha - y_cam * arriba + z_cam * mira


class HistorialOdom:
    """Poses de odometría acumuladas de los STATE, para interpolar en el instante de cada cuadro."""

    def __init__(self, conservar_s: float = 5.0, extrapolar_s: float = 0.2, salto_m: float = 0.5):
        self.conservar = int(conservar_s * 1e9)
        self.extrapolar = int(extrapolar_s * 1e9)
        self.salto = salto_m
        self.reinicios = 0          # saltos de odometría o reloj: quien la use debe olvidar lo anterior
        self._t: list[int] = []
        self._p: list[tuple[float, float, float]] = []

    def __len__(self) -> int:
        return len(self._t)

    def vaciar(self) -> None:
        self._t.clear()
        self._p.clear()

    def agregar(self, muestras) -> None:
        """`muestras`: [[t_ns, x, y, yaw], ...] en orden creciente (pueden repetirse entre STATE)."""
        muestras = list(muestras)
        if not muestras:
            return
        # Reloj hacia atrás: la Pi se reinició.
        if self._t and muestras[-1][0] < self._t[-1] - 1_000_000_000:
            self.vaciar()
            self.reinicios += 1
        for t, x, y, yaw in muestras:
            if self._t and t <= self._t[-1]:
                continue
            if self._t and t - self._t[-1] < 500_000_000 and \
                    np.hypot(x - self._p[-1][0], y - self._p[-1][1]) > self.salto:
                self.vaciar()        # el EKF se reinició: las poses viejas son de otro marco
                self.reinicios += 1
            self._t.append(int(t))
            self._p.append((float(x), float(y), float(yaw)))
        i = bisect.bisect_left(self._t, self._t[-1] - self.conservar)
        del self._t[:i], self._p[:i]

    def ultima(self) -> tuple[float, float, float] | None:
        return self._p[-1] if self._p else None

    def t_ultima(self) -> int | None:
        return self._t[-1] if self._t else None

    def pose_en(self, t_ns: int) -> tuple[float, float, float] | None:
        """Pose interpolada en t_ns. Extrapola un poco hacia delante (el cuadro puede llegar antes
        que su STATE). None si el historial no cubre ese instante."""
        n = len(self._t)
        if n == 0:
            return None
        if t_ns < self._t[0]:
            return self._p[0] if self._t[0] - t_ns <= self.extrapolar else None
        if t_ns > self._t[-1]:
            if t_ns - self._t[-1] > self.extrapolar:
                return None
            if n == 1:
                return self._p[0]
            i = n - 2
        else:
            i = max(bisect.bisect_right(self._t, t_ns) - 1, 0)
            if i >= n - 1:
                return self._p[-1]
            if self._t[i + 1] - self._t[i] > 500_000_000:      # hueco: no inventar
                return None
        (x0, y0, a0), (x1, y1, a1) = self._p[i], self._p[i + 1]
        f = (t_ns - self._t[i]) / (self._t[i + 1] - self._t[i])
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), envolver(a0 + f * envolver(a1 - a0))


class FusionPiernas:
    """Un tag en cada pierna -> un solo punto: el centro entre los dos.

    Si uno se esconde, el que queda se corrige con la última separación vista, para que la estimación
    no salte de una pierna a la otra (ese salto parece velocidad y engaña sobre hacia dónde va).
    """

    def __init__(self, memoria_s: float = 3.0):
        self.memoria = int(memoria_s * 1e9)
        self.reiniciar()

    def reiniciar(self) -> None:
        self._desfase: dict[int, tuple[int, np.ndarray]] = {}     # id -> (t, tag - centro) en odom

    def __call__(self, t_ns: int, puntos: dict[int, np.ndarray]) -> np.ndarray:
        """`puntos`: {id del tag: posición en odom}, al menos uno."""
        if len(puntos) > 1:
            centro = np.mean(list(puntos.values()), axis=0)
            for i, p in puntos.items():
                self._desfase[i] = (t_ns, p - centro)
            return centro
        (i, p), = puntos.items()
        t, desfase = self._desfase.get(i, (0, None))
        return p if desfase is None or t_ns - t > self.memoria else p - desfase


class KalmanPersona:
    """Persona en `odom` con velocidad constante: estado [x, y, vx, vy] (Welch y Bishop 2006).

    En odom, el giro del propio robot no parece movimiento de la persona. Adaptado del
    PersonTracker de la v1, con sellos de captura en vez de pasos dt.
    """

    def __init__(self, accel_std: float = 0.8, ruido_m: float = 0.04, puerta: float = 13.8,
                 v_max: float = 1.2, horizonte_s: float = 1.5, reinicio_s: float = 3.0):
        self.accel_std = accel_std    # cuánto puede cambiar la velocidad [m/s^2]
        self.ruido_m = ruido_m        # ruido de la posición del tag a 1 m; crece con la distancia
        self.puerta = puerta          # Mahalanobis^2 máximo (13.8 = 99.9 % con 2 g. de libertad)
        self.v_max = v_max
        self.horizonte = horizonte_s  # no se extrapola la velocidad más allá de esto
        self.reinicio = reinicio_s
        self.reiniciar()

    def reiniciar(self) -> None:
        self.x: np.ndarray | None = None
        self.P: np.ndarray | None = None
        self.t_ns = 0

    @property
    def iniciado(self) -> bool:
        return self.x is not None

    def iniciar(self, t_ns: int, z, distancia: float = 1.0) -> None:
        r = self._var(distancia)
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.P = np.diag([r, r, 0.25, 0.25])
        self.t_ns = t_ns

    def _var(self, distancia: float) -> float:
        return (self.ruido_m * max(distancia, 0.5)) ** 2

    def _propagar(self, dt: float):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt ** 2 / 2, 0], [0, dt ** 2 / 2], [dt, 0], [0, dt]])
        return F @ self.x, F @ self.P @ F.T + G @ G.T * self.accel_std ** 2

    def actualizar(self, t_ns: int, z, distancia: float = 1.0) -> bool:
        """Fusiona una posición medida en odom. False si la puerta la rechaza."""
        dt = (t_ns - self.t_ns) / 1e9
        if self.x is None or dt > self.reinicio or dt < -0.5:
            self.iniciar(t_ns, z, distancia)
            return True
        x, P = self._propagar(max(dt, 0.0))
        H = np.eye(2, 4)
        R = np.eye(2) * self._var(distancia)
        innov = np.asarray(z) - H @ x
        S = H @ P @ H.T + R
        if innov @ np.linalg.solve(S, innov) > self.puerta:
            return False
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ innov
        v = np.linalg.norm(self.x[2:])
        if v > self.v_max:
            self.x[2:] *= self.v_max / v
        self.P = (np.eye(4) - K @ H) @ P
        self.t_ns = t_ns
        return True

    def posicion(self, t_ns: int | None = None) -> np.ndarray | None:
        """Posición (predicha en t_ns; la velocidad deja de extrapolarse tras `horizonte`)."""
        if self.x is None:
            return None
        dt = 0.0 if t_ns is None else min(max((t_ns - self.t_ns) / 1e9, 0.0), self.horizonte)
        return self.x[:2] + self.x[2:] * dt

    def velocidad(self) -> np.ndarray:
        return np.zeros(2) if self.x is None else self.x[2:].copy()
