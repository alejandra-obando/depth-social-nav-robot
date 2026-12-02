#!/usr/bin/env python3
"""Fake server speaking the cam_streamer protocol, to test the receiver without the Pi.

Usage:  streamer_simulator.py [--port 5600] [--camera 0 | --folder DIR | --synthetic] [--fps 25] [--quality 50]
  --camera     index of the PC webcam (default)
  --synthetic  simulated person with the tag drawn (comes closer, moves away and hides), no camera
  --folder     folder recorded with video_receiver.py --record (looped with the original
               intervals)
"""
import argparse
import os
import socket
import time

import protocol as p
from video_receiver import read_jsonl

HELLO = {"v": 1, "jpeg_quality": 50, "cams": [
    {"id": 0, "name": "d415", "w": 640, "h": 480, "fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0},
    {"id": 1, "name": "c270", "w": 640, "h": 480, "fx": None, "fy": None, "cx": None, "cy": None}]}


def webcam_source(index: int, fps: float, quality: int):
    import cv2
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise SystemExit(f"could not open camera {index}")
    n, dt = 0, 1.0 / fps
    try:
        while True:
            t0 = time.monotonic()
            ok, img = cap.read()
            if not ok:
                raise SystemExit("the camera did not deliver a frame")
            g = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (640, 480))
            ok, jpg = cv2.imencode(".jpg", g, [cv2.IMWRITE_JPEG_QUALITY, quality])
            yield 0, n, time.monotonic_ns(), jpg.tobytes()
            n += 1
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
    finally:
        cap.release()


def folder_source(folder: str):
    rows = list(read_jsonl(os.path.join(folder, "frames.jsonl")))
    if not rows:
        raise SystemExit("frames.jsonl is empty")
    base = time.monotonic_ns()
    lap = 0
    while True:
        t_start = rows[0]["t_capture_ns"]
        dur = rows[-1]["t_capture_ns"] - t_start + 33_000_000
        for r in rows:
            wait = (base + (r["t_capture_ns"] - t_start)) / 1e9 - time.monotonic_ns() / 1e9
            if wait > 0:
                time.sleep(wait)
            with open(os.path.join(folder, r["file"]), "rb") as f:
                yield r["cam_id"], r["frame_id"] + lap * 10**6, time.monotonic_ns(), f.read()
        base += dur
        lap += 1


def synthetic_source(scene, fps: float, quality: int):
    """`scene()` -> grey 640x480 image (see synthetic_scene.py)."""
    import cv2
    n, dt = 0, 1.0 / fps
    while True:
        t0 = time.monotonic()
        t_ns = time.monotonic_ns()
        _, jpg = cv2.imencode(".jpg", scene(), [cv2.IMWRITE_JPEG_QUALITY, quality])
        yield 0, n, t_ns, jpg.tobytes()
        n += 1
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def serve(cli: socket.socket, source) -> None:
    """Sends HELLO and the frames of `source` to a client until it disconnects."""
    try:
        cli.sendall(p.pack_hello(HELLO))
        for cam, fid, t, jpg in source:
            cli.sendall(p.pack_frame(cam, fid, t, jpg))
    except OSError:
        print("client disconnected", flush=True)
    finally:
        source.close()
        cli.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--port", type=int, default=p.VIDEO_PORT)
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--folder")
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--fps", type=float, default=25.0)
    ap.add_argument("--quality", type=int, default=50)
    a = ap.parse_args()

    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", a.port))
    srv.listen(1)
    print(f"simulator listening on {a.port}", flush=True)
    try:
        while True:
            cli, addr = srv.accept()
            cli.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print("client", addr, flush=True)
            if a.folder:
                source = folder_source(a.folder)
            elif a.synthetic:
                from synthetic_scene import script
                source = synthetic_source(script(), a.fps, a.quality)
            else:
                source = webcam_source(a.camera, a.fps, a.quality)
            serve(cli, source)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
