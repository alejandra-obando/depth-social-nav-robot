"""Protocol of the robot_core <-> PC control channel (docs/architecture_v2.md §4).

TWIN of software/pc/protocol.py: the formats must match (checked by pc/tests/test_integration.py).
Little-endian; message [type:u8][len:u32] + UTF-8 JSON payload.

  STATE (3)  robot -> PC, 20 Hz   {"v":1,"seq","t_ns","fsm":{"state","previous","t_in_state","frozen"},
             "authority","person":null|PERSON,"corners":{"start","far","start_seen","far_seen","last",
             "phase"},"safety":{"mode","v_max","reason"},"health":{"cmd_age","odom_age","scan_age",
             "depth_age","nav_age","latency_ms","link_down"},"final_cmd":{"vx","w","source"},
             "odom":[[t_ns,x,y,yaw],...],"voices":[[n,name],...]}   (odom ~1 s, newest last)
  CMD   (4)  PC -> robot, one per frame  {"vx","w","t_capture_ns","person":null|PERSON}
  EVENT (5)  PC -> robot          {"event","t_capture_ns","data":{}}
  PERSON     {"x","y","vx","vy","age","role","predicted"}   (odom frame, m and m/s)

Every t_*_ns is the Pi's CLOCK_MONOTONIC (the cam_streamer clock).
"""
from __future__ import annotations

import json
import math
import struct
from dataclasses import asdict

from .core.engine import TrackingCmd
from .core.events import Event, EventType
from .core.state import GlobalState, Person, Pose

STATE = 3
CMD = 4
EVENT = 5
DEPTH = 16
CAM_SELECT = 17

CONTROL_PORT = 5601
VERSION = 1

_HEADER = struct.Struct("<BI")
_DEPTH = struct.Struct("<QHHf")
HEADER_LEN = _HEADER.size
MAX_LEN = 16 * 1024 * 1024


class ProtocolError(ValueError):
    pass


def pack_message(kind: int, payload: bytes) -> bytes:
    return _HEADER.pack(kind, len(payload)) + payload


def recv_exact(sock, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("connection closed")
        buf += chunk
    return bytes(buf)


def read_message(sock, maximum: int = MAX_LEN) -> tuple[int, bytes]:
    kind, length = _HEADER.unpack(recv_exact(sock, HEADER_LEN))
    if length > maximum:
        raise ProtocolError(f"absurd len: {length}")
    return kind, recv_exact(sock, length) if length else b""


def _json(data: dict) -> bytes:
    return json.dumps(data, separators=(",", ":"), allow_nan=False).encode()


def _object(payload: bytes) -> dict:
    try:
        d = json.loads(payload.decode())
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ProtocolError(f"invalid JSON: {e}") from e
    if not isinstance(d, dict):
        raise ProtocolError("a JSON object was expected")
    return d


def _num(d: dict, key: str) -> float:
    v = d.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ProtocolError(f"invalid field {key}: {v!r}")
    return float(v)


def _int(d: dict, key: str) -> int:
    v = d.get(key)
    if isinstance(v, bool) or not isinstance(v, int):
        raise ProtocolError(f"invalid field {key}: {v!r}")
    return v


def state_to_dict(e: GlobalState, odom: list[Pose], seq: int, voices=()) -> dict:
    return {
        "v": VERSION, "seq": seq, "t_ns": e.t_ns,
        "fsm": {"state": e.fsm.state.value,
                "previous": e.fsm.previous.value if e.fsm.previous else None,
                "t_in_state": round(e.fsm.t_in_state, 3), "frozen": e.fsm.frozen},
        "authority": e.authority.value,
        "person": asdict(e.person) if e.person else None,
        "corners": asdict(e.corners),
        "safety": {"mode": e.safety.mode.value, "v_max": e.safety.v_max, "reason": e.safety.reason},
        "health": asdict(e.health),
        "final_cmd": asdict(e.final_cmd),
        "odom": [[p.t_ns, round(p.x, 4), round(p.y, 4), round(p.yaw, 5)] for p in odom],
        # Last FSM phrases as [number, name], so that the PC can say them.
        "voices": [list(v) for v in voices],
    }


def pack_state(e: GlobalState, odom: list[Pose], seq: int, voices=()) -> bytes:
    return pack_message(STATE, _json(state_to_dict(e, odom, seq, voices)))


def unpack_cmd(payload: bytes) -> TrackingCmd:
    d = _object(payload)
    person = d.get("person")
    if person is not None:
        if not isinstance(person, dict):
            raise ProtocolError("invalid person")
        person = Person(*(_num(person, k) for k in ("x", "y", "vx", "vy", "age")),
                        str(person.get("role", "")), bool(person.get("predicted")))
    return TrackingCmd(_num(d, "vx"), _num(d, "w"), _int(d, "t_capture_ns"), person)


def unpack_event(payload: bytes) -> tuple[Event, int]:
    d = _object(payload)
    try:
        kind = EventType(d.get("event"))
    except ValueError as e:
        raise ProtocolError(f"unknown event: {d.get('event')!r}") from e
    data = d.get("data") or {}
    if not isinstance(data, dict):
        raise ProtocolError("invalid data")
    return Event(kind, data), _int(d, "t_capture_ns")


def pack_cam_select(mask: int, fps_d415: int, fps_c270: int) -> bytes:
    return pack_message(CAM_SELECT, struct.pack("<BBB", mask, fps_d415, fps_c270))


def unpack_depth(payload: bytes) -> tuple[int, int, int, float, bytes]:
    if len(payload) < _DEPTH.size:
        raise ProtocolError("incomplete DEPTH")
    t, w, h, s = _DEPTH.unpack_from(payload)
    return t, w, h, s, bytes(payload[_DEPTH.size:])
