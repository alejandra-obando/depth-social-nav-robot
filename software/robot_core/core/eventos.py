"""Eventos de la FSM (docs/arquitectura_v2.md §6). Los procesos emiten eventos; nunca fijan el estado."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class Tipo(str, Enum):
    # Seguimiento (PC)
    PERSONA_VISTA = "PERSONA_VISTA"
    PERSONA_PERDIDA = "PERSONA_PERDIDA"
    PERSONA_LEJOS = "PERSONA_LEJOS"
    PERSONA_CERCA = "PERSONA_CERCA"
    ESQUINA_VISTA = "ESQUINA_VISTA"            # datos: {"rol", "x", "y"} en odom
    PERSONA_DETRAS = "PERSONA_DETRAS"          # la cámara trasera la ve detrás del robot
    PERSONA_NO_DETRAS = "PERSONA_NO_DETRAS"    # GUIDE: la trasera lleva un rato sin verla cerca
    # Navegación (robot)
    OBSTACULO_DINAMICO = "OBSTACULO_DINAMICO"
    OBSTACULO_LIBRE = "OBSTACULO_LIBRE"
    ESQUINA_LIDAR = "ESQUINA_LIDAR"            # datos: {"x", "y"} en odom
    ESQUINA_ALCANZADA = "ESQUINA_ALCANZADA"
    INICIO_ALCANZADO = "INICIO_ALCANZADO"
    VUELTA_COMPLETA = "VUELTA_COMPLETA"        # TURN_AROUND: giró 180° y avanzó
    # Robot
    ENLACE_CAIDO = "ENLACE_CAIDO"
    ENLACE_OK = "ENLACE_OK"


DE_SEGUIMIENTO = frozenset({Tipo.PERSONA_VISTA, Tipo.PERSONA_PERDIDA, Tipo.PERSONA_LEJOS,
                            Tipo.PERSONA_CERCA, Tipo.ESQUINA_VISTA, Tipo.PERSONA_DETRAS,
                            Tipo.PERSONA_NO_DETRAS})
DE_NAVEGACION = frozenset({Tipo.OBSTACULO_DINAMICO, Tipo.OBSTACULO_LIBRE, Tipo.ESQUINA_LIDAR,
                           Tipo.ESQUINA_ALCANZADA, Tipo.INICIO_ALCANZADO, Tipo.VUELTA_COMPLETA})
DE_ROBOT = frozenset({Tipo.ENLACE_CAIDO, Tipo.ENLACE_OK})


@dataclass(frozen=True)
class Evento:
    tipo: Tipo
    datos: dict = field(default_factory=dict)

    @property
    def prioridad(self) -> int:
        """Orden dentro de un tick: robot (enlace), navegación, seguimiento."""
        return 0 if self.tipo in DE_ROBOT else 1 if self.tipo in DE_NAVEGACION else 2
