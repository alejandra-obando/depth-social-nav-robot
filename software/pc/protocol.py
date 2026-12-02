"""Protocol of the video channel. Must match software/cam_streamer/protocol.h.

All little-endian. Message: [type:u8][len:u32] + payload.
  HELLO (1)  UTF-8 JSON with version and intrinsics per camera.
  FRAME (2)  cam_id:u8, frame_id:u32, t_capture_ns:u64 (the Pi's CLOCK_MONOTONIC), grey jpeg.
  STATE (3), CMD (4), EVENT (5): control channel with robot_core, UTF-8 JSON payload. Exact
             format in docs/architecture_v2.md §4; twin in software/robot_core/protocol.py.
    STATE    {"v","seq","t_ns","fsm":{"state","previous","t_in_state","frozen"},"authority",
              "person","corners","safety","health","final_cmd","odom":[[t_ns,x,y,yaw],...]}
    CMD      {"vx","w","t_capture_ns","person":null|{"x","y","vx","vy","age","role","predicted"}}
    EVENT    {"event","t_capture_ns","data":{}}
  DEPTH (16), CAM_SELECT (17): local Unix socket on the robot.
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

VIDEO_PORT = 5600
CONTROL_PORT = 5601
CONTROL_VERSION = 1

_HEADER = struct.Struct("<BI")
_FRAME = struct.Struct("<BIQ")
_DEPTH = struct.Struct("<QHHf")
HEADER_LEN = _HEADER.size  # 5
FRAME_PREFIX_LEN = _FRAME.size  # 13
LEN_MAX = 16 * 1024 * 1024


class ProtocolError(ValueError):
    pass


@dataclass
class Frame:
    cam_id: int
    frame_id: int
    t_capture_ns: int
    jpeg: bytes


def pack_header(kind: int, length: int) -> bytes:
    return _HEADER.pack(kind, length)


def unpack_header(data: bytes) -> tuple[int, int]:
    if len(data) < HEADER_LEN:
        raise ProtocolError("incomplete header")
    kind, length = _HEADER.unpack_from(data)
    if length > LEN_MAX:
        raise ProtocolError(f"absurd len: {length}")
    return kind, length


def pack_message(kind: int, payload: bytes) -> bytes:
    return pack_header(kind, len(payload)) + payload


def pack_frame(cam_id: int, frame_id: int, t_capture_ns: int, jpeg: bytes) -> bytes:
    """Complete FRAME message (header included)."""
    return pack_message(FRAME, _FRAME.pack(cam_id, frame_id, t_capture_ns) + jpeg)


def unpack_frame(payload: bytes) -> Frame:
    if len(payload) < FRAME_PREFIX_LEN:
        raise ProtocolError("incomplete FRAME")
    cam_id, frame_id, t = _FRAME.unpack_from(payload)
    return Frame(cam_id, frame_id, t, bytes(payload[FRAME_PREFIX_LEN:]))


def pack_hello(info: dict) -> bytes:
    return pack_message(HELLO, json.dumps(info, separators=(",", ":")).encode())


def unpack_hello(payload: bytes) -> dict:
    try:
        return json.loads(payload.decode())
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ProtocolError(f"invalid HELLO: {e}") from e


def pack_cam_select(mask: int, fps_d415: int, fps_c270: int) -> bytes:
    return pack_message(CAM_SELECT, struct.pack("<BBB", mask, fps_d415, fps_c270))


def unpack_cam_select(payload: bytes) -> tuple[int, int, int]:
    if len(payload) < 3:
        raise ProtocolError("incomplete CAM_SELECT")
    return struct.unpack_from("<BBB", payload)


def pack_depth(t_capture_ns: int, w: int, h: int, depth_scale: float, data: bytes) -> bytes:
    return pack_message(DEPTH, _DEPTH.pack(t_capture_ns, w, h, depth_scale) + data)


def unpack_depth(payload: bytes) -> tuple[int, int, int, float, bytes]:
    if len(payload) < _DEPTH.size:
        raise ProtocolError("incomplete DEPTH")
    t, w, h, s = _DEPTH.unpack_from(payload)
    return t, w, h, s, bytes(payload[_DEPTH.size:])


def _pack_json(kind: int, data: dict) -> bytes:
    return pack_message(kind, json.dumps(data, separators=(",", ":"), allow_nan=False).encode())


def pack_cmd(vx: float, w: float, t_capture_ns: int, person: dict | None = None) -> bytes:
    """`person`: {"x","y","vx","vy","age","role","predicted"} in odom, or None."""
    return _pack_json(CMD, {"vx": float(vx), "w": float(w), "t_capture_ns": int(t_capture_ns),
                            "person": person})


def pack_event(event: str, t_capture_ns: int, data: dict | None = None) -> bytes:
    return _pack_json(EVENT, {"event": event, "t_capture_ns": int(t_capture_ns), "data": data or {}})


def unpack_state(payload: bytes) -> dict:
    try:
        d = json.loads(payload.decode())
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ProtocolError(f"invalid STATE: {e}") from e
    if not isinstance(d, dict) or d.get("v") != CONTROL_VERSION or "fsm" not in d or "odom" not in d:
        raise ProtocolError("STATE of unknown version or incomplete")
    return d


def recv_exact(sock, n: int) -> bytes:
    """Reads exactly n bytes; ConnectionError if the other end closes."""
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("connection closed")
        buf += chunk
    return bytes(buf)


def read_message(sock) -> tuple[int, bytes]:
    kind, length = unpack_header(recv_exact(sock, HEADER_LEN))
    return kind, recv_exact(sock, length) if length else b""
