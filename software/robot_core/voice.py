"""FSM phrases. The robot does NOT play them: a speaker powered from the Pi overloads its USB
(30 Nov, 20:02) and the cameras, the LiDAR and the base drop out.

Here they are only written to the log; they travel in every STATE and are played on the PC
(software/pc/pc_voice.py). The robot speaks Spanish, so the phrases stay in Spanish.
"""
from __future__ import annotations

import logging

log = logging.getLogger("robot_core")

# name in the FSM -> (file, phrase in Spanish, English meaning). start/found/corner are shared with v1.
PHRASES = {
    "ready_follow": ("start.wav", "Ya estoy listo, te sigo", "I'm ready, I'll follow you"),
    "found": ("found.wav", "Te encontré", "Found you"),
    "lost": ("lost_you.wav", "Te perdí, acércate por favor", "I lost you, please come closer"),
    "too_far": ("slow_down.wav", "Más despacio, por favor", "Slower, please"),
    "no_link": ("no_link.wav", "Sin conexión", "No connection"),
    "corner": ("corner.wav", "Fase uno completa. Ahora te guío de regreso",
               "Phase one complete. Now I'll guide you back"),
    "step_aside": ("aside.wav", "Llegamos a la esquina. Hazte a un lado, por favor",
                   "We reached the corner. Please step aside"),
    "get_behind": ("get_behind.wav", "Ponte detrás de mí, por favor", "Please stand behind me"),
    "follow_me": ("guide.wav", "Sígueme", "Follow me"),
    "arrived": ("done.wav", "Llegamos. Fin del recorrido", "We arrived. End of the route"),
    "excuse_me": ("excuse_me.wav", "Permiso, por favor", "Excuse me, please"),
}

# Older recordings on the Pi (~/.config/social_nav/voice) still use the Spanish file names.
LEGACY_FILES = {"te_perdi.wav": "lost_you.wav", "mas_despacio.wav": "slow_down.wav",
                "sin_conexion.wav": "no_link.wav", "ponte_detras.wav": "get_behind.wav",
                "permiso.wav": "excuse_me.wav"}


class Voice:
    def say(self, name: str) -> None:
        if name not in PHRASES:
            log.error("unknown phrase: %s", name)
            return
        log.info("voice (played on the PC): %s", PHRASES[name][1])
