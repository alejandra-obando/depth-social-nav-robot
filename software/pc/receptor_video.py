#!/usr/bin/env python3
"""Receptor del canal de video de cam_streamer.

Uso:  receptor_video.py <ip> [--puerto 5600] [--ver] [--grabar DIR]

Latencia aparente: los relojes de la Pi y del PC no estan sincronizados, asi que se mide
(t_llegada_pc - t_captura_pi) menos el minimo visto; es decir, cuanto peor que el mejor caso.
"""
import argparse
import json
import os
import socket
import threading
import time
from dataclasses import dataclass

import protocolo as p

SILENCIO_S = 1.5


def decodificar(jpeg: bytes):
    """JPEG -> imagen en gris, igual en vivo y al repetir una grabación."""
    import cv2
    import numpy as np
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)


def leer_jsonl(ruta):
    """Registros de un .jsonl de una grabación; se detiene en una última línea cortada."""
    with open(ruta) as f:
        for linea in f:
            if linea.strip():
                try:
                    yield json.loads(linea)
                except json.JSONDecodeError:
                    return


@dataclass
class Cuadro:
    cam_id: int
    frame_id: int
    t_captura_ns: int
    t_recv_ns: int
    jpeg: bytes
    imagen: object = None  # ndarray gris, decodificado bajo demanda


class ReceptorVideo:
    """Cliente TCP con reconexion. Solo conserva el ultimo cuadro recibido."""

    def __init__(self, ip: str, puerto: int = p.PUERTO_VIDEO, grabar: str | None = None):
        self.ip, self.puerto = ip, puerto
        self.hello: dict | None = None
        self._cv = threading.Condition()
        self._ultimo: Cuadro | None = None
        self._entregado = True
        self._parar = threading.Event()
        self._hilo = threading.Thread(target=self._bucle, daemon=True)
        self._sock: socket.socket | None = None
        self._min_off: int | None = None
        # estadisticas (ventana)
        self._n = 0
        self._bytes = 0
        self._lat_ms = 0.0
        self._t_est = time.monotonic()
        self._sel: bytes | None = None  # ultimo CAM_SELECT, se reenvia al reconectar
        self._grab = None
        if grabar:
            os.makedirs(grabar, exist_ok=True)
            self._dir = grabar
            self._grab = open(os.path.join(grabar, "frames.jsonl"), "a", buffering=1)

    def iniciar(self):
        self._hilo.start()
        return self

    def seleccionar_camara(self, mask: int, fps_d415: int, fps_c270: int):
        """Pide al streamer que camaras enviar (bit0 = D415, bit1 = C270) y a que fps.
        Uso de herramientas del PC (calibracion); en operacion lo decide robot_core."""
        self._sel = p.pack_cam_select(mask, fps_d415, fps_c270)
        s = self._sock
        if s:
            try:
                s.sendall(self._sel)
            except OSError:
                pass

    def cerrar(self):
        self._parar.set()
        if self._sock:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self._hilo.join(timeout=3)
        if self._grab:
            self._grab.close()

    def ultimo_cuadro(self, timeout: float | None = None) -> Cuadro | None:
        """Cuadro mas reciente aun no entregado (los viejos se descartan); decodifica solo ese.
        Espera hasta `timeout` s (None = indefinido, 0 = no espera). None si no hay nuevo."""
        with self._cv:
            self._cv.wait_for(lambda: not self._entregado or self._parar.is_set(), timeout)
            if self._entregado:
                return None
            c, self._entregado = self._ultimo, True
        if c.imagen is None:
            c.imagen = decodificar(c.jpeg)
        return c

    def estadisticas(self) -> dict:
        """fps, kB medio y latencia aparente media desde la llamada anterior."""
        ahora = time.monotonic()
        dt = max(ahora - self._t_est, 1e-9)
        n = self._n
        r = {"fps": n / dt, "kb_medio": (self._bytes / n / 1024) if n else 0.0,
             "lat_ms": (self._lat_ms / n) if n else 0.0}
        self._n, self._bytes, self._lat_ms, self._t_est = 0, 0, 0.0, ahora
        return r

    # ------------------------------------------------------------------
    def _bucle(self):
        while not self._parar.is_set():
            try:
                s = socket.create_connection((self.ip, self.puerto), timeout=2)
                # Sin datos en este tiempo se reconecta: tras un corte de WiFi el FIN del robot se
                # pierde y un recv sin limite quedaria colgado para siempre.
                s.settimeout(SILENCIO_S)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = s
                self._min_off = None
                if self._sel:
                    s.sendall(self._sel)
                self._leer(s)
            except (OSError, ConnectionError, p.ProtocoloError):
                pass
            finally:
                if self._sock:
                    self._sock.close()
                    self._sock = None
            self._parar.wait(0.5)

    def _leer(self, s):
        while not self._parar.is_set():
            tipo, payload = p.leer_mensaje(s)
            t_recv = time.monotonic_ns()
            if tipo == p.HELLO:
                self.hello = p.unpack_hello(payload)
                if self._grab:
                    with open(os.path.join(self._dir, "hello.json"), "w") as f:
                        json.dump(self.hello, f)
            elif tipo == p.FRAME:
                f = p.unpack_frame(payload)
                c = Cuadro(f.cam_id, f.frame_id, f.t_captura_ns, t_recv, f.jpeg)
                off = t_recv - f.t_captura_ns
                if self._min_off is None or off < self._min_off:
                    self._min_off = off
                self._n += 1
                self._bytes += len(f.jpeg)
                self._lat_ms += (off - self._min_off) / 1e6
                if self._grab:
                    self._guardar(c)
                with self._cv:
                    self._ultimo, self._entregado = c, False
                    self._cv.notify_all()

    def _guardar(self, c: Cuadro):
        nombre = f"cam{c.cam_id}_{c.frame_id:08d}.jpg"
        with open(os.path.join(self._dir, nombre), "wb") as f:
            f.write(c.jpeg)
        self._grab.write(json.dumps({
            "archivo": nombre, "cam_id": c.cam_id, "frame_id": c.frame_id,
            "t_captura_ns": c.t_captura_ns, "t_recv_ns": c.t_recv_ns, "bytes": len(c.jpeg)}) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("ip")
    ap.add_argument("--puerto", type=int, default=p.PUERTO_VIDEO)
    ap.add_argument("--ver", action="store_true", help="mostrar con cv2.imshow (q para salir)")
    ap.add_argument("--grabar", metavar="DIR", help="guardar cada FRAME crudo (jpg + frames.jsonl)")
    a = ap.parse_args()
    rx = ReceptorVideo(a.ip, a.puerto, a.grabar).iniciar()
    ultimo_log = time.monotonic()
    try:
        while True:
            c = rx.ultimo_cuadro(timeout=0.2)
            if c is not None and a.ver:
                import cv2
                cv2.imshow(f"cam{c.cam_id}", c.imagen)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            if time.monotonic() - ultimo_log >= 2.0:
                e = rx.estadisticas()
                ultimo_log = time.monotonic()
                print(f"{e['fps']:.1f} fps  {e['kb_medio']:.1f} kB/cuadro  "
                      f"latencia aparente {e['lat_ms']:.1f} ms", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rx.cerrar()


if __name__ == "__main__":
    main()
