"""Protocolo del canal de video. Debe coincidir con software/cam_streamer/protocol.h.

Todo little-endian. Mensaje: [tipo:u8][len:u32] + payload.
  HELLO (1)  JSON UTF-8 con version e intrinsecos por camara.
  FRAME (2)  cam_id:u8, frame_id:u32, t_captura_ns:u64 (CLOCK_MONOTONIC de la Pi), jpeg gris.
  STATE (3), CMD (4), EVENT (5): canal de control con robot_core, payload JSON UTF-8. Formato
             exacto en docs/arquitectura_v2.md §4; gemelo en software/robot_core/protocolo.py.
    STATE    {"v","seq","t_ns","fsm":{"estado","previo","t_en_estado","congelado"},"autoridad",
              "persona","esquinas","seguridad","salud","cmd_final","odom":[[t_ns,x,y,yaw],...]}
    CMD      {"vx","w","t_captura_ns","persona":null|{"x","y","vx","vy","edad","rol","predicha"}}
    EVENT    {"evento","t_captura_ns","datos":{}}
  DEPTH (16), CAM_SELECT (17): socket Unix local en el robot.
"""
import json
import struct
from dataclasses import dataclass

HELLO = 1
FRAME = 2
STATE = 3
CMD = 4
EVENT = 5
DEPTH = 16
CAM_SELECT = 17

CAM_D415 = 0
CAM_C270 = 1

PUERTO_VIDEO = 5600
PUERTO_CONTROL = 5601
VERSION_CONTROL = 1

_HEADER = struct.Struct("<BI")
_FRAME = struct.Struct("<BIQ")
_DEPTH = struct.Struct("<QHHf")
HEADER_LEN = _HEADER.size  # 5
FRAME_PREFIX_LEN = _FRAME.size  # 13
LEN_MAX = 16 * 1024 * 1024


class ProtocoloError(ValueError):
    pass


@dataclass
class Frame:
    cam_id: int
    frame_id: int
    t_captura_ns: int
    jpeg: bytes


def pack_header(tipo: int, largo: int) -> bytes:
    return _HEADER.pack(tipo, largo)


def unpack_header(datos: bytes) -> tuple[int, int]:
    if len(datos) < HEADER_LEN:
        raise ProtocoloError("encabezado incompleto")
    tipo, largo = _HEADER.unpack_from(datos)
    if largo > LEN_MAX:
        raise ProtocoloError(f"len absurdo: {largo}")
    return tipo, largo


def pack_mensaje(tipo: int, payload: bytes) -> bytes:
    return pack_header(tipo, len(payload)) + payload


def pack_frame(cam_id: int, frame_id: int, t_captura_ns: int, jpeg: bytes) -> bytes:
    """Mensaje FRAME completo (encabezado incluido)."""
    return pack_mensaje(FRAME, _FRAME.pack(cam_id, frame_id, t_captura_ns) + jpeg)


def unpack_frame(payload: bytes) -> Frame:
    if len(payload) < FRAME_PREFIX_LEN:
        raise ProtocoloError("FRAME incompleto")
    cam_id, frame_id, t = _FRAME.unpack_from(payload)
    return Frame(cam_id, frame_id, t, bytes(payload[FRAME_PREFIX_LEN:]))


def pack_hello(info: dict) -> bytes:
    return pack_mensaje(HELLO, json.dumps(info, separators=(",", ":")).encode())


def unpack_hello(payload: bytes) -> dict:
    try:
        return json.loads(payload.decode())
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ProtocoloError(f"HELLO invalido: {e}") from e


def pack_cam_select(mask: int, fps_d415: int, fps_c270: int) -> bytes:
    return pack_mensaje(CAM_SELECT, struct.pack("<BBB", mask, fps_d415, fps_c270))


def unpack_cam_select(payload: bytes) -> tuple[int, int, int]:
    if len(payload) < 3:
        raise ProtocoloError("CAM_SELECT incompleto")
    return struct.unpack_from("<BBB", payload)


def pack_depth(t_captura_ns: int, w: int, h: int, depth_scale: float, datos: bytes) -> bytes:
    return pack_mensaje(DEPTH, _DEPTH.pack(t_captura_ns, w, h, depth_scale) + datos)


def unpack_depth(payload: bytes) -> tuple[int, int, int, float, bytes]:
    if len(payload) < _DEPTH.size:
        raise ProtocoloError("DEPTH incompleto")
    t, w, h, s = _DEPTH.unpack_from(payload)
    return t, w, h, s, bytes(payload[_DEPTH.size:])


def _pack_json(tipo: int, datos: dict) -> bytes:
    return pack_mensaje(tipo, json.dumps(datos, separators=(",", ":"), allow_nan=False).encode())


def pack_cmd(vx: float, w: float, t_captura_ns: int, persona: dict | None = None) -> bytes:
    """`persona`: {"x","y","vx","vy","edad","rol","predicha"} en odom, o None."""
    return _pack_json(CMD, {"vx": float(vx), "w": float(w), "t_captura_ns": int(t_captura_ns),
                            "persona": persona})


def pack_event(evento: str, t_captura_ns: int, datos: dict | None = None) -> bytes:
    return _pack_json(EVENT, {"evento": evento, "t_captura_ns": int(t_captura_ns), "datos": datos or {}})


def unpack_state(payload: bytes) -> dict:
    try:
        d = json.loads(payload.decode())
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ProtocoloError(f"STATE invalido: {e}") from e
    if not isinstance(d, dict) or d.get("v") != VERSION_CONTROL or "fsm" not in d or "odom" not in d:
        raise ProtocoloError("STATE de version desconocida o incompleto")
    return d


def recv_exacto(sock, n: int) -> bytes:
    """Lee exactamente n bytes; ConnectionError si el otro extremo cierra."""
    buf = bytearray()
    while len(buf) < n:
        trozo = sock.recv(n - len(buf))
        if not trozo:
            raise ConnectionError("conexion cerrada")
        buf += trozo
    return bytes(buf)


def leer_mensaje(sock) -> tuple[int, bytes]:
    tipo, largo = unpack_header(recv_exacto(sock, HEADER_LEN))
    return tipo, recv_exacto(sock, largo) if largo else b""
