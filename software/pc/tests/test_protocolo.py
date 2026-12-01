import socket
import struct

import pytest

import protocolo as p


def test_header_ida_y_vuelta():
    b = p.pack_header(p.FRAME, 12345)
    assert b == bytes([2, 0x39, 0x30, 0, 0])  # little-endian
    assert p.unpack_header(b) == (p.FRAME, 12345)


def test_header_incompleto_y_absurdo():
    with pytest.raises(p.ProtocoloError):
        p.unpack_header(b"\x01\x00")
    with pytest.raises(p.ProtocoloError):
        p.unpack_header(struct.pack("<BI", 2, 0xFFFFFFFF))


def test_frame_ida_y_vuelta():
    jpeg = bytes(range(256)) * 3
    msg = p.pack_frame(1, 0xDEADBEEF, 2**40 + 7, jpeg)
    tipo, largo = p.unpack_header(msg)
    assert tipo == p.FRAME and largo == len(msg) - p.HEADER_LEN == 13 + len(jpeg)
    f = p.unpack_frame(msg[p.HEADER_LEN:])
    assert (f.cam_id, f.frame_id, f.t_captura_ns, f.jpeg) == (1, 0xDEADBEEF, 2**40 + 7, jpeg)


def test_frame_incompleto():
    with pytest.raises(p.ProtocoloError):
        p.unpack_frame(b"\x00" * 5)


def test_hello_ida_y_vuelta():
    info = {"v": 1, "cams": [{"id": 0, "fx": 600.5, "fy": None}]}
    msg = p.pack_hello(info)
    assert p.unpack_header(msg)[0] == p.HELLO
    assert p.unpack_hello(msg[p.HEADER_LEN:]) == info


def test_cam_select_y_depth():
    msg = p.pack_cam_select(0b11, 12, 25)
    assert p.unpack_cam_select(msg[p.HEADER_LEN:]) == (3, 12, 25)
    d = p.pack_depth(99, 4, 2, 0.001, b"\x01\x02" * 8)
    t, w, h, s, datos = p.unpack_depth(d[p.HEADER_LEN:])
    assert (t, w, h, datos) == (99, 4, 2, b"\x01\x02" * 8) and s == pytest.approx(0.001)


def test_leer_mensaje_por_socket():
    a, b = socket.socketpair()
    a.sendall(p.pack_frame(0, 1, 2, b"abc") + p.pack_mensaje(p.EVENT, b""))
    tipo, pl = p.leer_mensaje(b)
    assert tipo == p.FRAME and p.unpack_frame(pl).jpeg == b"abc"
    assert p.leer_mensaje(b) == (p.EVENT, b"")
    a.close()
    with pytest.raises(ConnectionError):
        p.leer_mensaje(b)
