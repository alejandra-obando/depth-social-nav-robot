import socket
import struct

import pytest

import protocol as p


def test_header_round_trip():
    b = p.pack_header(p.FRAME, 12345)
    assert b == bytes([2, 0x39, 0x30, 0, 0])  # little-endian
    assert p.unpack_header(b) == (p.FRAME, 12345)


def test_header_incomplete_and_absurd():
    with pytest.raises(p.ProtocolError):
        p.unpack_header(b"\x01\x00")
    with pytest.raises(p.ProtocolError):
        p.unpack_header(struct.pack("<BI", 2, 0xFFFFFFFF))


def test_frame_round_trip():
    jpeg = bytes(range(256)) * 3
    msg = p.pack_frame(1, 0xDEADBEEF, 2**40 + 7, jpeg)
    kind, length = p.unpack_header(msg)
    assert kind == p.FRAME and length == len(msg) - p.HEADER_LEN == 13 + len(jpeg)
    f = p.unpack_frame(msg[p.HEADER_LEN:])
    assert (f.cam_id, f.frame_id, f.t_capture_ns, f.jpeg) == (1, 0xDEADBEEF, 2**40 + 7, jpeg)


def test_frame_incomplete():
    with pytest.raises(p.ProtocolError):
        p.unpack_frame(b"\x00" * 5)


def test_hello_round_trip():
    info = {"v": 1, "cams": [{"id": 0, "fx": 600.5, "fy": None}]}
    msg = p.pack_hello(info)
    assert p.unpack_header(msg)[0] == p.HELLO
    assert p.unpack_hello(msg[p.HEADER_LEN:]) == info


def test_cam_select_and_depth():
    msg = p.pack_cam_select(0b11, 12, 25)
    assert p.unpack_cam_select(msg[p.HEADER_LEN:]) == (3, 12, 25)
    d = p.pack_depth(99, 4, 2, 0.001, b"\x01\x02" * 8)
    t, w, h, s, data = p.unpack_depth(d[p.HEADER_LEN:])
    assert (t, w, h, data) == (99, 4, 2, b"\x01\x02" * 8) and s == pytest.approx(0.001)


def test_read_message_from_socket():
    a, b = socket.socketpair()
    a.sendall(p.pack_frame(0, 1, 2, b"abc") + p.pack_message(p.EVENT, b""))
    kind, pl = p.read_message(b)
    assert kind == p.FRAME and p.unpack_frame(pl).jpeg == b"abc"
    assert p.read_message(b) == (p.EVENT, b"")
    a.close()
    with pytest.raises(ConnectionError):
        p.read_message(b)
