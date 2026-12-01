"""Protocolo del canal de control robot_core <-> PC (docs/arquitectura_v2.md §4).

GEMELO de software/pc/protocolo.py: los formatos deben coincidir (lo comprueba
pc/tests/test_integracion.py). Little-endian; mensaje [tipo:u8][len:u32] + payload JSON UTF-8.

  STATE (3)  robot -> PC, 20 Hz   {"v":1,"seq","t_ns","fsm":{"estado","previo","t_en_estado","congelado"},
             "autoridad","persona":null|PERSONA,"esquinas":{"inicio","lejana","inicio_vista",
             "lejana_vista","fase"},"seguridad":{"modo","v_max","motivo"},"salud":{"edad_cmd","edad_odom",
             "edad_scan","edad_profundidad","edad_navegacion","latencia_ms","enlace_caido"},
             "cmd_final":{"vx","w","origen"},"odom":[[t_ns,x,y,yaw],...]}   (~1 s, el más nuevo al final)
  CMD   (4)  PC -> robot, uno por cuadro  {"vx","w","t_captura_ns","persona":null|PERSONA}
  EVENT (5)  PC -> robot          {"evento","t_captura_ns","datos":{}}
  PERSONA    {"x","y","vx","vy","edad","rol","predicha"}   (marco odom, m y m/s)

Todos los t_*_ns son CLOCK_MONOTONIC de la Pi (el reloj de cam_streamer).
"""
from __future__ import annotations

import json
import math
import struct
from dataclasses import asdict

from .core.estado import EstadoGlobal, Persona, Pose
from .core.eventos import Evento, Tipo
from .core.nucleo import CmdSeguimiento

STATE = 3
CMD = 4
EVENT = 5
DEPTH = 16
CAM_SELECT = 17

PUERTO_CONTROL = 5601
VERSION = 1

_HEADER = struct.Struct("<BI")
_DEPTH = struct.Struct("<QHHf")
HEADER_LEN = _HEADER.size
LEN_MAX = 16 * 1024 * 1024


class ProtocoloError(ValueError):
    pass


def pack_mensaje(tipo: int, payload: bytes) -> bytes:
    return _HEADER.pack(tipo, len(payload)) + payload


def recv_exacto(sock, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        trozo = sock.recv(n - len(buf))
        if not trozo:
            raise ConnectionError("conexion cerrada")
        buf += trozo
    return bytes(buf)


def leer_mensaje(sock, maximo: int = LEN_MAX) -> tuple[int, bytes]:
    tipo, largo = _HEADER.unpack(recv_exacto(sock, HEADER_LEN))
    if largo > maximo:
        raise ProtocoloError(f"len absurdo: {largo}")
    return tipo, recv_exacto(sock, largo) if largo else b""


def _json(datos: dict) -> bytes:
    return json.dumps(datos, separators=(",", ":"), allow_nan=False).encode()


def _objeto(payload: bytes) -> dict:
    try:
        d = json.loads(payload.decode())
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ProtocoloError(f"JSON invalido: {e}") from e
    if not isinstance(d, dict):
        raise ProtocoloError("se esperaba un objeto JSON")
    return d


def _num(d: dict, clave: str) -> float:
    v = d.get(clave)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ProtocoloError(f"campo {clave} invalido: {v!r}")
    return float(v)


def _entero(d: dict, clave: str) -> int:
    v = d.get(clave)
    if isinstance(v, bool) or not isinstance(v, int):
        raise ProtocoloError(f"campo {clave} invalido: {v!r}")
    return v


def estado_a_dict(e: EstadoGlobal, odom: list[Pose], seq: int, voces=()) -> dict:
    return {
        "v": VERSION, "seq": seq, "t_ns": e.t_ns,
        "fsm": {"estado": e.fsm.estado.value,
                "previo": e.fsm.previo.value if e.fsm.previo else None,
                "t_en_estado": round(e.fsm.t_en_estado, 3), "congelado": e.fsm.congelado},
        "autoridad": e.autoridad.value,
        "persona": asdict(e.persona) if e.persona else None,
        "esquinas": asdict(e.esquinas),
        "seguridad": {"modo": e.seguridad.modo.value, "v_max": e.seguridad.v_max, "motivo": e.seguridad.motivo},
        "salud": asdict(e.salud),
        "cmd_final": asdict(e.cmd_final),
        "odom": [[p.t_ns, round(p.x, 4), round(p.y, 4), round(p.yaw, 5)] for p in odom],
        # Últimas frases de la FSM como [número, nombre], para que el PC pueda decirlas.
        "voces": [list(v) for v in voces],
    }


def pack_state(e: EstadoGlobal, odom: list[Pose], seq: int, voces=()) -> bytes:
    return pack_mensaje(STATE, _json(estado_a_dict(e, odom, seq, voces)))


def unpack_cmd(payload: bytes) -> CmdSeguimiento:
    d = _objeto(payload)
    persona = d.get("persona")
    if persona is not None:
        if not isinstance(persona, dict):
            raise ProtocoloError("persona invalida")
        persona = Persona(*(_num(persona, k) for k in ("x", "y", "vx", "vy", "edad")),
                          str(persona.get("rol", "")), bool(persona.get("predicha")))
    return CmdSeguimiento(_num(d, "vx"), _num(d, "w"), _entero(d, "t_captura_ns"), persona)


def unpack_event(payload: bytes) -> tuple[Evento, int]:
    d = _objeto(payload)
    try:
        tipo = Tipo(d.get("evento"))
    except ValueError as e:
        raise ProtocoloError(f"evento desconocido: {d.get('evento')!r}") from e
    datos = d.get("datos") or {}
    if not isinstance(datos, dict):
        raise ProtocoloError("datos invalidos")
    return Evento(tipo, datos), _entero(d, "t_captura_ns")


def pack_cam_select(mask: int, fps_d415: int, fps_c270: int) -> bytes:
    return pack_mensaje(CAM_SELECT, struct.pack("<BBB", mask, fps_d415, fps_c270))


def unpack_depth(payload: bytes) -> tuple[int, int, int, float, bytes]:
    if len(payload) < _DEPTH.size:
        raise ProtocoloError("DEPTH incompleto")
    t, w, h, s = _DEPTH.unpack_from(payload)
    return t, w, h, s, bytes(payload[_DEPTH.size:])
