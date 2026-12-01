"""Dibuja el tag de la persona como lo vería la D415, para probar sin robot ni cámara."""
from __future__ import annotations

import time

import cv2
import numpy as np

from deteccion import cargar_roles
from estimacion import MontajeCamara, a_robot
from simulador_streamer import HELLO

ANCHO, ALTO, F, CX, CY = (HELLO["cams"][0][k] for k in ("w", "h", "fx", "cx", "cy"))
TAMANO = cargar_roles()["persona_espalda"].tamano
FONDO = 150


def imagen_tag(tag_id: int = 0, celda: int = 16) -> np.ndarray:
    """Tag36h11 (8x8 celdas) con un margen blanco de una celda."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    img = cv2.aruco.generateImageMarker(d, tag_id, 8 * celda)
    return cv2.copyMakeBorder(img, celda, celda, celda, celda, cv2.BORDER_CONSTANT, value=255)


def dibujar(persona, pose=(0.0, 0.0, 0.0), otros=()) -> np.ndarray:
    """Imagen gris con el tag en `persona` (x, y en odom; None = no se ve), de frente a la cámara y
    a su altura, vista desde el robot en `pose`. `otros`: más tags como [(id, tamaño, (x, y))]."""
    img = np.full((ALTO, ANCHO), FONDO, np.uint8)
    tags = [(0, TAMANO, persona)] if persona is not None else []
    for tag_id, tamano, punto in [*tags, *otros]:
        _pegar(img, tag_id, tamano, *MontajeCamara().a_camara(a_robot(pose, punto)))
    return img


def _pegar(img, tag_id: int, tamano: float, x: float, z: float, y: float = 0.0) -> None:
    if z < 0.25:
        return
    tag = imagen_tag(tag_id)
    h = tamano * 10 / 8 / 2                                  # medio lado con el margen
    k = 2                                                    # se dibuja al doble y se reduce
    destino = np.float32([[(F * (x + sx * h) / z + CX) * k, (F * (y + sy * h) / z + CY) * k]
                          for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    n = tag.shape[0]
    origen = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
    grande = cv2.resize(img, (ANCHO * k, ALTO * k), interpolation=cv2.INTER_NEAREST)
    cv2.warpPerspective(tag, cv2.getPerspectiveTransform(origen - 0.5, destino - 0.5), (ANCHO * k, ALTO * k),
                        dst=grande, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT)
    img[:] = cv2.resize(grande, (ANCHO, ALTO), interpolation=cv2.INTER_AREA)


def guion(periodo: float = 20.0):
    """Persona de demostración (marco de la salida del robot): entra a 1.1 m, se mueve y se oculta."""
    t0 = time.monotonic()

    def escena():
        t = (time.monotonic() - t0) % periodo
        if t < 2.0 or 12.0 <= t < 16.0:                      # sin persona / oclusión larga
            return dibujar(None)
        return dibujar((1.15 + 0.25 * np.sin(t / 2), 0.25 * np.sin(t / 3)))

    return escena
