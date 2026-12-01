"""Une el núcleo con la E/S (control TCP, voz, cámaras). Lo usan el adaptador ROS y el simulado."""
from __future__ import annotations

import json
import logging
from collections import deque

from . import protocolo as p
from .core.estado import Estado, Pose
from .core.fsm import CAMARA, CAMARA_AJUSTE
from .core.nucleo import Nucleo

PERIODO = 0.05      # lazo principal a 20 Hz
log = logging.getLogger("robot_core")


class Robot:
    def __init__(self, servidor, voz, camaras=None, nucleo: Nucleo | None = None, registro: str | None = None,
                 nube=None):
        self.servidor, self.voz, self.camaras = servidor, voz, camaras
        self.nube = nube                   # GrabadorNube o None (grabación de la profundidad para el video)
        self.nucleo = nucleo or Nucleo()
        self._seq = 0
        self._voces = deque(maxlen=8)      # viajan en cada STATE: perder uno no pierde la frase
        self._n_voz = 0
        self._previo = None
        self._t_resumen = 0
        self._registro = open(registro, "a", buffering=1) if registro else None

    def odom(self, t_ns: int, x: float, y: float, yaw: float) -> None:
        self.nucleo.recibir_odom(Pose(t_ns, x, y, yaw))

    def paso(self, t_ns: int) -> tuple[float, float]:
        """Un tick: devuelve el (vx, w) que hay que publicar."""
        for tipo, payload, t_rx in self.servidor.recibidos():
            try:
                if tipo == p.CMD:
                    self.nucleo.recibir_cmd(p.unpack_cmd(payload), t_rx)
                elif tipo == p.EVENT:
                    self.nucleo.recibir_evento(*p.unpack_event(payload), t_rx)
            except p.ProtocoloError as e:
                log.warning("mensaje invalido del PC: %s", e)
        prof = self.camaras.profundidad() if self.camaras is not None else None
        if prof is not None:
            self.nucleo.recibir_profundidad(prof)

        salida = self.nucleo.tick(t_ns)
        e = salida.estado
        for v in salida.voces:
            self.voz.decir(v)
            self._n_voz += 1
            self._voces.append((self._n_voz, v))
        if self.camaras is not None:
            afinando = e.fsm.estado == Estado.GUIDE and self.nucleo.navegacion.afinando
            self.camaras.seleccionar(*(CAMARA_AJUSTE if afinando else CAMARA[e.fsm.estado]))
        self._seq += 1
        odom = self.nucleo.historial_odom()
        if self.nube is not None and prof is not None and odom:
            self.nube.guardar(prof, odom[-1], e.fsm.estado.value, self.nucleo.ultimo_scan)
        self.servidor.publicar(p.pack_state(e, odom, self._seq, self._voces))
        self._anotar(e, odom, t_ns)
        return e.cmd_final.vx, e.cmd_final.w

    def cerrar(self) -> None:
        self.servidor.cerrar()
        if self.camaras is not None:
            self.camaras.cerrar()
        if self.nube is not None:
            self.nube.cerrar()
        if self._registro:
            self._registro.close()

    def _anotar(self, e, odom, t_ns):
        clave = (e.fsm.estado, e.fsm.congelado)
        if clave != self._previo:
            log.info("FSM: %s%s", e.fsm.estado.value, " (congelada, sin enlace)" if e.fsm.congelado else "")
            self._previo = clave
        if t_ns - self._t_resumen >= 2_000_000_000:
            self._t_resumen = t_ns
            s = e.salud
            log.info("%s cmd=(%.3f, %.3f) origen=%s edad_cmd=%s odom=%s latencia=%s ms descartados=%d",
                     e.fsm.estado.value, e.cmd_final.vx, e.cmd_final.w, e.cmd_final.origen,
                     _seg(s.edad_cmd), _seg(s.edad_odom),
                     "-" if s.latencia_ms is None else f"{s.latencia_ms:.0f}", self.nucleo.descartados)
        if self._registro:
            self._registro.write(json.dumps(p.estado_a_dict(e, odom[-1:], self._seq)) + "\n")


def _seg(v):
    return "-" if v is None else f"{v:.2f}s"
