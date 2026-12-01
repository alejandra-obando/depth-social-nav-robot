"""Detección de AprilTags por rol, robusta a cambios de iluminación (docs/arquitectura_v2.md §8).

Estrategia contra la iluminación, de barata a cara:
  1. En la cámara (cam_streamer): exposición automática sin bajar fps, contraluz y antiparpadeo 60 Hz.
  2. Cascada de preprocesado en el PC, solo mientras falte el rol buscado:
       crudo  -> CLAHE (contraste local: sombras, contraluz, reflejos parciales)
              -> gamma automática (imagen global muy oscura o muy clara).
     El crudo es el caso normal y no cuesta nada extra; las otras variantes solo se pagan
     cuando el tag no aparece.
  3. Filtro de detecciones: hamming == 0 y decision_margin >= umbral (sale de la calibración).
  4. Si se ven varios tags del mismo rol, `detectar` da el de mayor decision_margin y
     `cascada` los da todos (la persona lleva uno en cada pierna).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml
from pupil_apriltags import Detector

AQUI = Path(__file__).resolve().parent
CAMARAS = {"d415": 0, "c270": 1}
# Intrínsecos nominales si el HELLO llega sin ellos (la calibración corrige la escala).
FX_NOMINAL = {0: 615.0, 1: 680.0}

VARIANTES = ("crudo", "clahe", "gamma")


@dataclass(frozen=True)
class Rol:
    nombre: str
    ids: tuple[int, ...]
    tamano: float
    camara: int


@dataclass
class Deteccion:
    rol: str
    tag_id: int
    margen: float
    distancia: float  # [m] centro del tag a la cámara (norma de t)
    x: float          # [m] lateral en el marco de la cámara (+ derecha)
    z: float          # [m] profundidad en el marco de la cámara
    lado_px: float    # lado medio del tag en píxeles
    esquinas: np.ndarray
    variante: str
    y: float = 0.0    # [m] vertical en el marco de la cámara (+ abajo)


@dataclass
class Intrinsecos:
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def de_hello(cls, hello: dict | None, cam: int, w: int = 640, h: int = 480) -> "Intrinsecos":
        for c in (hello or {}).get("cams", []):
            if c.get("id") == cam and c.get("fx"):
                return cls(c["fx"], c["fy"], c["cx"], c["cy"])
        f = FX_NOMINAL[cam] * w / 640
        return cls(f, f, (w - 1) / 2, (h - 1) / 2)


def cargar_roles(ruta: str | Path = AQUI / "tags.yaml") -> dict[str, Rol]:
    datos = yaml.safe_load(Path(ruta).read_text())
    roles, vistos = {}, {}
    for nombre, r in datos["roles"].items():
        for i in r["ids"]:
            if i in vistos:
                raise ValueError(f"tag {i} está en dos roles: {vistos[i]} y {nombre}")
            vistos[i] = nombre
        roles[nombre] = Rol(nombre, tuple(r["ids"]), float(r["tamano"]), CAMARAS[r["camara"]])
    return roles


_CLAHE = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))


def preprocesar(img: np.ndarray, variante: str) -> np.ndarray:
    if variante == "crudo":
        return img
    if variante == "clahe":
        return _CLAHE.apply(img)
    if variante == "gamma":
        # Lleva la mediana de brillo hacia 0.5: oscura -> gamma < 1 aclara; clara -> gamma > 1.
        # Mediana por histograma: igual que np.median y ~6 veces más rápida.
        h = np.cumsum(cv2.calcHist([img], [0], None, [256], [0, 256]).ravel())
        med = float(np.searchsorted(h, (img.size - 1) // 2 + 1) + np.searchsorted(h, img.size // 2 + 1)) / 2 / 255.0
        med = min(max(med, 0.02), 0.98)
        g = np.log(0.5) / np.log(med)
        lut = (np.clip((np.arange(256) / 255.0) ** g, 0, 1) * 255).astype(np.uint8)
        return cv2.LUT(img, lut)
    raise ValueError(variante)


class _Detector(Detector):
    def __del__(self):
        """El destructor de pupil_apriltags libera las familias antes que el detector y con varios
        hilos revienta (segfault). Hay un detector por proceso: se deja que el sistema lo libere."""


@dataclass
class DetectorTags:
    roles: dict[str, Rol] = field(default_factory=cargar_roles)
    margen_min: float = 20.0
    decimar: float = 1.0
    hilos: int = 2

    def __post_init__(self):
        self._det = _Detector(families="tag36h11", nthreads=self.hilos, quad_decimate=self.decimar,
                             refine_edges=True, decode_sharpening=0.25)
        self._rol_de_id = {i: r for r in self.roles.values() for i in r.ids}

    def detectar_variante(self, img: np.ndarray, intr: Intrinsecos, variante: str,
                          margen_min: float | None = None) -> list[Deteccion]:
        """Todas las detecciones válidas de una variante (sin elegir por rol)."""
        mm = self.margen_min if margen_min is None else margen_min
        out = []
        # Pose con tag_size = 1 y luego se escala por el tamaño del rol (t es lineal en el tamaño).
        dets = self._det.detect(preprocesar(img, variante), estimate_tag_pose=True,
                                camera_params=(intr.fx, intr.fy, intr.cx, intr.cy), tag_size=1.0)
        for d in dets:
            rol = self._rol_de_id.get(d.tag_id)
            if rol is None or d.hamming != 0 or d.decision_margin < mm:
                continue
            out.append(self._pose(d, rol, variante))
        return out

    def cascada(self, img: np.ndarray, intr: Intrinsecos, rol: str | None = None) -> list[Deteccion]:
        """Detecciones (una por ID, mayor margen primero) de las variantes crudo -> CLAHE -> gamma,
        parando en la primera en que aparezca `rol` (None: cualquier tag). Incluye los demás roles
        vistos en las variantes probadas."""
        por_id: dict[int, Deteccion] = {}
        for v in VARIANTES:
            for d in self.detectar_variante(img, intr, v):
                if d.tag_id not in por_id or d.margen > por_id[d.tag_id].margen:
                    por_id[d.tag_id] = d
            if any(rol in (None, d.rol) for d in por_id.values()):
                break
        return sorted(por_id.values(), key=lambda d: -d.margen)

    def detectar(self, img: np.ndarray, intr: Intrinsecos) -> dict[str, Deteccion]:
        """La mejor detección (mayor margen) de cada rol visto."""
        mejores: dict[str, Deteccion] = {}
        for d in self.cascada(img, intr):
            mejores.setdefault(d.rol, d)
        return mejores

    @staticmethod
    def _pose(d, rol: Rol, variante: str) -> Deteccion:
        t = np.asarray(d.pose_t, float).ravel() * rol.tamano
        c = d.corners
        lado = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
        return Deteccion(rol.nombre, d.tag_id, float(d.decision_margin), float(np.linalg.norm(t)),
                         float(t[0]), float(t[2]), lado, c, variante, float(t[1]))
