#!/usr/bin/env python3
"""Servidor falso con el protocolo de cam_streamer, para probar el receptor sin la Pi.

Uso:  simulador_streamer.py [--puerto 5600] [--camara 0 | --carpeta DIR | --sintetico] [--fps 25] [--calidad 50]
  --camara   indice de la webcam del PC (por defecto)
  --sintetico  persona simulada con el tag dibujado (se acerca, se aleja y se oculta), sin camara
  --carpeta  carpeta grabada con receptor_video.py --grabar (se repite en bucle con los
             intervalos originales)
"""
import argparse
import os
import socket
import time

import protocolo as p
from receptor_video import leer_jsonl

HELLO = {"v": 1, "jpeg_quality": 50, "cams": [
    {"id": 0, "name": "d415", "w": 640, "h": 480, "fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0},
    {"id": 1, "name": "c270", "w": 640, "h": 480, "fx": None, "fy": None, "cx": None, "cy": None}]}


def fuente_webcam(indice: int, fps: float, calidad: int):
    import cv2
    cap = cv2.VideoCapture(indice)
    if not cap.isOpened():
        raise SystemExit(f"no se pudo abrir la camara {indice}")
    n, dt = 0, 1.0 / fps
    try:
        while True:
            t0 = time.monotonic()
            ok, img = cap.read()
            if not ok:
                raise SystemExit("la camara no entrego cuadro")
            g = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (640, 480))
            ok, jpg = cv2.imencode(".jpg", g, [cv2.IMWRITE_JPEG_QUALITY, calidad])
            yield 0, n, time.monotonic_ns(), jpg.tobytes()
            n += 1
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
    finally:
        cap.release()


def fuente_carpeta(carpeta: str):
    filas = list(leer_jsonl(os.path.join(carpeta, "frames.jsonl")))
    if not filas:
        raise SystemExit("frames.jsonl vacio")
    base = time.monotonic_ns()
    vuelta = 0
    while True:
        t_ini = filas[0]["t_captura_ns"]
        dur = filas[-1]["t_captura_ns"] - t_ini + 33_000_000
        for r in filas:
            espera = (base + (r["t_captura_ns"] - t_ini)) / 1e9 - time.monotonic_ns() / 1e9
            if espera > 0:
                time.sleep(espera)
            with open(os.path.join(carpeta, r["archivo"]), "rb") as f:
                yield r["cam_id"], r["frame_id"] + vuelta * 10**6, time.monotonic_ns(), f.read()
        base += dur
        vuelta += 1


def fuente_sintetica(escena, fps: float, calidad: int):
    """`escena()` -> imagen gris 640x480 (ver escena_sintetica.py)."""
    import cv2
    n, dt = 0, 1.0 / fps
    while True:
        t0 = time.monotonic()
        t_ns = time.monotonic_ns()
        _, jpg = cv2.imencode(".jpg", escena(), [cv2.IMWRITE_JPEG_QUALITY, calidad])
        yield 0, n, t_ns, jpg.tobytes()
        n += 1
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def atender(cli: socket.socket, fuente) -> None:
    """Envia HELLO y los cuadros de `fuente` a un cliente hasta que se desconecte."""
    try:
        cli.sendall(p.pack_hello(HELLO))
        for cam, fid, t, jpg in fuente:
            cli.sendall(p.pack_frame(cam, fid, t, jpg))
    except OSError:
        print("cliente desconectado", flush=True)
    finally:
        fuente.close()
        cli.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--puerto", type=int, default=p.PUERTO_VIDEO)
    ap.add_argument("--camara", type=int, default=0)
    ap.add_argument("--carpeta")
    ap.add_argument("--sintetico", action="store_true")
    ap.add_argument("--fps", type=float, default=25.0)
    ap.add_argument("--calidad", type=int, default=50)
    a = ap.parse_args()

    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", a.puerto))
    srv.listen(1)
    print(f"simulador escuchando en {a.puerto}", flush=True)
    try:
        while True:
            cli, dir_ = srv.accept()
            cli.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print("cliente", dir_, flush=True)
            if a.carpeta:
                fuente = fuente_carpeta(a.carpeta)
            elif a.sintetico:
                from escena_sintetica import guion
                fuente = fuente_sintetica(guion(), a.fps, a.calidad)
            else:
                fuente = fuente_webcam(a.camara, a.fps, a.calidad)
            atender(cli, fuente)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
