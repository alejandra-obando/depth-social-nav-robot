"""Frases de la FSM. El robot NO las reproduce: el altavoz alimentado desde la Pi le provoca
sobrecorriente en el USB (30-nov, 20:02) y se caen las cámaras, el LiDAR y la base.

Aquí solo se anotan en el log; viajan en cada STATE y suenan en el PC (software/pc/voz_pc.py).
"""
from __future__ import annotations

import logging

log = logging.getLogger("robot_core")

# nombre en la FSM -> (archivo, frase). start/found/corner se comparten con la v1.
FRASES = {
    "guiame": ("start.wav", "Ya estoy listo, te sigo"),
    "encontrado": ("found.wav", "Te encontré"),
    "perdido": ("te_perdi.wav", "Te perdí, acércate por favor"),
    "lejos": ("mas_despacio.wav", "Más despacio, por favor"),
    "sin_conexion": ("sin_conexion.wav", "Sin conexión"),
    "esquina": ("corner.wav", "Fase uno completa. Ahora te guío de regreso"),
    "apartate": ("aside.wav", "Llegamos a la esquina. Hazte a un lado, por favor"),
    "ponte_detras": ("ponte_detras.wav", "Ponte detrás de mí, por favor"),
    "sigueme": ("guide.wav", "Sígueme"),
    "llegamos": ("done.wav", "Llegamos. Fin del recorrido"),
    "permiso": ("permiso.wav", "Permiso, por favor"),
}


class Voz:
    def decir(self, nombre: str) -> None:
        if nombre not in FRASES:
            log.error("frase desconocida: %s", nombre)
            return
        log.info("voz (suena en el PC): %s", FRASES[nombre][1])
