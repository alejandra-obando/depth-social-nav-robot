"""Interfaz de navegación (docs/arquitectura_v2.md §9). Python puro.

PARA ALEJANDRA Y MARÍA ALEJANDRA: reemplacen lo que devuelve `crear_navegacion()` por su clase
(puede vivir en otro archivo de core/). Con eso basta: el núcleo ya llama a `tick` a 20 Hz,
aplica el modo en el árbitro y entrega los eventos a la FSM.
Hoy devuelve `NavegacionSocial` (core/navegacion_social.py: grilla LiDAR, bloqueo dinámico y
evasión VFH), que hereda `NavegacionEsquina` (core/maniobra.py: llegar a la esquina, darse la vuelta
y recorrer al revés la ruta de la fase 1 en GUIDE).

  - `scan`: `Barrido` más reciente del LD19 (marco base_laser: x 0.089 m, yaw -90°) o None.
  - `obstaculos_profundidad`: `Profundidad` más reciente de la D415 (Z16 crudo) o None.
  - `odom`: `Pose` más reciente (odometry/filtered) o None.
  - `estado`: `EstadoGlobal`; la persona seguida está en `estado.persona` (marco odom).

Comprueben la antigüedad de `scan.t_ns` y `profundidad.t_ns` contra `estado.t_ns`: se entrega el
último dato aunque sea viejo. Si `tick` lanza una excepción o tarda demasiado, el árbitro
detiene el robot a los 300 ms.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .estado import EstadoGlobal, Modo, Pose
from .eventos import Evento


@dataclass(frozen=True)
class Barrido:
    t_ns: int
    angulo_min: float
    incremento: float
    rango_min: float
    rango_max: float
    rangos: tuple | list


@dataclass(frozen=True)
class Profundidad:
    t_ns: int
    ancho: int
    alto: int
    escala: float        # metros por unidad
    datos: bytes         # ancho*alto uint16 little-endian, por filas


@dataclass(frozen=True)
class SalidaNavegacion:
    modo: Modo = Modo.PASS
    v_max: float | None = None                    # para LIMIT
    cmd: tuple[float, float] | None = None        # para OVERRIDE o cuando navegación tiene la autoridad
    eventos: list[Evento] = field(default_factory=list)


class Navegacion:
    afinando = False      # en GUIDE: pide la cámara delantera a más fps para buscar el tag de llegada

    def acepta(self, evento: Evento, estado: EstadoGlobal) -> bool:
        """False para ignorar un evento de seguimiento (el núcleo no lo anota ni lo pasa a la FSM)."""
        return True

    def tick(self, scan: Barrido | None, obstaculos_profundidad: Profundidad | None,
             odom: Pose | None, estado: EstadoGlobal) -> SalidaNavegacion:
        raise NotImplementedError


def crear_navegacion() -> Navegacion:
    from .navegacion_social import NavegacionSocial     # aquí: importa de este módulo
    return NavegacionSocial()
