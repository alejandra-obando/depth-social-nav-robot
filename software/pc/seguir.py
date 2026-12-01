#!/usr/bin/env python3
"""Seguimiento de la persona, en el PC (docs/arquitectura_v2.md §8).

  .venv/bin/python seguir.py <ip_pi> [--ver] [--grabar DIR]     en vivo (antes: social-nav-v2 en la Pi)
  .venv/bin/python seguir.py --reproducir DIR [--ver]           repite una grabación sin robot

  --ver      ventana con la imagen, el tag, la distancia, el estado de la FSM y el cmd (q para salir)
  --grabar   guarda cuadros + STATE + decisiones en DIR (vacío o nuevo)
  --voz      las frases del robot suenan en este PC (el robot nunca reproduce audio)
  --reproducir  corre el mismo pipeline sobre DIR; usa el estado de la FSM grabado (no mueve nada)
"""
import argparse
import json
import os
import time

import cv2
import numpy as np

from cliente_control import ClienteControl
from deteccion import DetectorTags, Intrinsecos
from protocolo import CAM_C270, CAM_D415, PUERTO_CONTROL, PUERTO_VIDEO
from receptor_video import Cuadro, ReceptorVideo, decodificar, leer_jsonl
from seguimiento import AQUI, ESTADO_VIEJO_S, ROL, ROL_DETRAS, Salida, Seguidor, cargar_config
from voz_pc import VozPC

REPETIDOS = ("PERSONA_LEJOS", "ESQUINA_VISTA", "PERSONA_DETRAS", "PERSONA_NO_DETRAS")    # no se imprimen: ya se ve en la línea


class Pipeline:
    """Cuadro + STATE -> detección -> Seguidor -> (cmd, eventos). Igual en vivo y repitiendo."""

    def __init__(self, config, hilos: int = 4):
        self.seguidor = Seguidor(config)
        self.detector = DetectorTags(margen_min=config.margen_min, hilos=hilos)
        self.ultimas_det = []

    def procesar(self, cuadro: Cuadro, hello: dict | None, estado: dict | None, edad: float) -> Salida:
        self.ultimas_det = []
        es_d415 = cuadro.cam_id == CAM_D415
        hay = cuadro.imagen is not None
        # La cámara trasera se mira mientras se espera a la persona y mientras se la guía.
        es_trasera = (cuadro.cam_id == CAM_C270 and estado is not None
                      and estado["fsm"]["estado"] in ("WAIT_PERSON", "GUIDE"))
        if hay and (es_d415 or es_trasera):
            alto, ancho = cuadro.imagen.shape
            intr = Intrinsecos.de_hello(hello, cuadro.cam_id, ancho, alto)
            rol = ROL if es_d415 else ROL_DETRAS
            self.ultimas_det = self.detector.cascada(cuadro.imagen, intr, rol)
        tags = {d.tag_id: (d.x, d.z) for d in self.ultimas_det if d.rol == ROL}
        esquinas = [(d.tag_id, d.rol, d.x, d.z) for d in self.ultimas_det if es_d415 and d.rol != ROL]
        trasera = [d.distancia for d in self.ultimas_det if d.rol == ROL_DETRAS] if es_trasera else None
        return self.seguidor.procesar(cuadro.t_captura_ns, tags or None, estado, edad,
                                      hay_imagen=es_d415 and hay, esquinas=esquinas, trasera=trasera)


def camara_visible(estado: dict | None) -> int:
    """La cámara que se muestra en la ventana (en WAIT_PERSON y después, la trasera)."""
    atras = estado is not None and estado["fsm"]["estado"] in ("WAIT_PERSON", "GUIDE", "DONE")
    return CAM_C270 if atras else CAM_D415


def dibujar(img, dets, s: Salida, estado: dict | None, edad: float):
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for det in dets:
        c = det.esquinas.astype(int)
        cv2.polylines(vis, [c], True, (0, 220, 0), 2)
        cv2.putText(vis, f"id{det.tag_id} {det.distancia:.2f}m m{det.margen:.0f} {det.variante}",
                    (int(c[0][0]), int(c[0][1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 2)
    fsm = estado["fsm"] if estado else None
    if fsm is None or edad > ESTADO_VIEJO_S:
        txt, color = "SIN ESTADO DEL ROBOT", (0, 0, 255)
    else:
        txt = f"FSM {fsm['estado']} {fsm['t_en_estado']:.1f}s" + (" CONGELADA" if fsm["congelado"] else "")
        color = (255, 255, 255)
    final = estado["cmd_final"] if estado else None
    if s.esquina is not None:
        txt += f"  esquina a {s.esquina:.2f} m"
    if s.lado:
        txt += "  buscando a la " + ("IZQUIERDA" if s.lado > 0 else "DERECHA")
    lineas = [(txt, color), (f"persona {s.presencia}  modo {s.modo}  "
                             + ("-" if s.distancia is None else
                                f"d={s.distancia:.2f} m  rumbo={np.degrees(s.rumbo):+.0f} deg"), (0, 255, 255)),
              (f"cmd PC  vx={s.vx:+.3f}  w={s.w:+.3f}   " + ("" if final is None else
               f"robot vx={final['vx']:+.3f} w={final['w']:+.3f} ({final['origen']})"), (255, 255, 255))]
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 68), (0, 0, 0), -1)
    for i, (t, col) in enumerate(lineas):
        cv2.putText(vis, t, (8, 18 + 21 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col, 1)
    return vis


def mostrar(vis, espera_ms: int = 1) -> bool:
    cv2.imshow("seguimiento", vis)
    return cv2.waitKey(espera_ms) & 0xFF != ord("q")


def linea(s: Salida, estado: dict | None) -> str:
    fsm = estado["fsm"]["estado"] if estado else "-"
    d = "-" if s.distancia is None else f"{s.distancia:.2f}"
    esq = "" if s.esquina is None else f" esquina={s.esquina:.2f}"
    return f"FSM {fsm:6s} persona {s.presencia:7s} {s.modo:7s} d={d} vx={s.vx:+.3f} w={s.w:+.3f}{esq}"


class EnVivo:
    def __init__(self, ip, config, puerto_video=PUERTO_VIDEO, puerto_control=PUERTO_CONTROL, grabar=None,
                 ver=False, callado=False, voz: VozPC | None = None):
        self.rx = ReceptorVideo(ip, puerto_video, grabar)
        self.voz = voz
        self.ctl = ClienteControl(ip, puerto_control, grabar, voz.oir if voz else None)
        self.pipe = Pipeline(config)
        self.ver, self.callado = ver, callado
        self._decisiones = open(os.path.join(grabar, "decisiones.jsonl"), "a", buffering=1) if grabar else None
        self._estado = None
        self._t_log = 0.0
        self._n = 0
        self._ms = 0.0

    def iniciar(self):
        self.rx.iniciar()
        self.ctl.iniciar()
        return self

    def paso(self, timeout: float = 0.1) -> bool:
        """Procesa el cuadro más reciente. False si el usuario cierra la ventana."""
        c = self.rx.ultimo_cuadro(timeout)
        ahora = time.monotonic()
        if c is None:
            if self.ver:
                return cv2.waitKey(1) & 0xFF != ord("q")
            if not self.callado and ahora - self._t_log > 2.0:
                self._t_log = ahora
                print("esperando video...", flush=True)
            return True
        estado, edad = self.ctl.estado()
        t0 = time.perf_counter()
        s = self.pipe.procesar(c, self.rx.hello, estado, edad)
        self._ms += (time.perf_counter() - t0) * 1000
        self._n += 1
        for e in s.eventos:
            self.ctl.enviar_evento(e, c.t_captura_ns, s.datos.get(e))
            if not self.callado and e not in REPETIDOS:
                print(f"evento {e}", flush=True)
        self.ctl.enviar_cmd(s.vx, s.w, c.t_captura_ns, s.persona)
        self._estado = estado or self._estado
        if self._decisiones:
            self._decisiones.write(json.dumps(_decision(c, s)) + "\n")
        if not self.callado and ahora - self._t_log >= 1.0:
            self._t_log = ahora
            e = self.rx.estadisticas()
            sin = "  SIN STATE" if edad > ESTADO_VIEJO_S else ""
            print(linea(s, self._estado)
                  + f"  | {e['fps']:.0f} fps lat+{e['lat_ms']:.0f} ms det {self._ms / max(self._n, 1):.0f} ms{sin}",
                  flush=True)
            self._n, self._ms = 0, 0.0
        if self.ver and c.imagen is not None and c.cam_id == camara_visible(self._estado):
            return mostrar(dibujar(c.imagen, self.pipe.ultimas_det, s, self._estado, edad))
        return True

    def cerrar(self):
        e, _ = self.ctl.estado()
        if e:                               # parar de forma explícita antes de cerrar
            self.ctl.enviar_cmd(0.0, 0.0, e["t_ns"])
        self.ctl.cerrar()
        self.rx.cerrar()
        if self.voz:
            self.voz.callar()
        if self._decisiones:
            self._decisiones.close()


def _decision(c: Cuadro, s: Salida) -> dict:
    return {"frame_id": c.frame_id, "t_captura_ns": c.t_captura_ns, "vx": s.vx, "w": s.w, "modo": s.modo,
            "eventos": s.eventos, "distancia": s.distancia, "persona": s.persona, "datos": s.datos,
            "esquina": s.esquina}


def reproducir(carpeta: str, config, ver: bool = False, callado: bool = False) -> list[dict]:
    """Repite una grabación cuadro a cuadro. Devuelve las decisiones."""
    cuadros = sorted(leer_jsonl(os.path.join(carpeta, "frames.jsonl")), key=lambda r: r["t_recv_ns"])
    ruta = os.path.join(carpeta, "state.jsonl")
    estados = list(leer_jsonl(ruta)) if os.path.exists(ruta) else []
    if not estados and not callado:
        print("aviso: no hay state.jsonl; sin odometría el seguimiento no puede estimar nada")
    hello = None
    if os.path.exists(os.path.join(carpeta, "hello.json")):
        with open(os.path.join(carpeta, "hello.json")) as f:
            hello = json.load(f)
    pipe = Pipeline(config)
    decisiones, i, ultimo, t_ultimo, anterior, t_log = [], 0, None, 0, None, None
    for r in cuadros:
        odom = []
        while i < len(estados) and estados[i]["t_recv_ns"] <= r["t_recv_ns"]:
            ultimo, t_ultimo = estados[i]["estado"], estados[i]["t_recv_ns"]
            odom.extend(ultimo["odom"])
            i += 1
        estado = dict(ultimo, odom=odom) if ultimo else None
        edad = (r["t_recv_ns"] - t_ultimo) / 1e9 if ultimo else float("inf")
        with open(os.path.join(carpeta, r["archivo"]), "rb") as f:
            jpeg = f.read()
        c = Cuadro(r["cam_id"], r["frame_id"], r["t_captura_ns"], r["t_recv_ns"], jpeg, decodificar(jpeg))
        s = pipe.procesar(c, hello, estado, edad)
        decisiones.append(_decision(c, s))
        if not callado:
            t = (r["t_recv_ns"] - cuadros[0]["t_recv_ns"]) / 1e9
            for e in s.eventos:
                if e not in REPETIDOS:
                    print(f"{t:7.2f}s evento {e}")
            if t_log is None or t - t_log >= 1.0:
                t_log = t
                print(f"{t:7.2f}s " + linea(s, ultimo))
        if ver and c.imagen is not None and c.cam_id == camara_visible(ultimo):
            espera = 1 if anterior is None else int(min(max((r["t_recv_ns"] - anterior) / 1e6, 1), 200))
            if not mostrar(dibujar(c.imagen, pipe.ultimas_det, s, ultimo, edad), espera):
                break
        anterior = r["t_recv_ns"]
    return decisiones


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("ip", nargs="?", help="IP de la Pi")
    ap.add_argument("--puerto-video", type=int, default=PUERTO_VIDEO)
    ap.add_argument("--puerto-control", type=int, default=PUERTO_CONTROL)
    ap.add_argument("--config", default=str(AQUI / "seguimiento.yaml"))
    ap.add_argument("--ver", action="store_true")
    ap.add_argument("--voz", action="store_true")
    ap.add_argument("--grabar", metavar="DIR")
    ap.add_argument("--reproducir", metavar="DIR")
    a = ap.parse_args()
    if bool(a.ip) == bool(a.reproducir):
        ap.error("indica la IP de la Pi o --reproducir DIR (uno de los dos)")
    config = cargar_config(a.config)
    if a.reproducir:
        d = reproducir(a.reproducir, config, a.ver)
        print(f"{len(d)} cuadros repetidos")
        return
    if a.grabar and os.path.isdir(a.grabar) and os.listdir(a.grabar):
        ap.error(f"{a.grabar} no está vacío: usa una carpeta nueva")
    voz = VozPC() if a.voz else None
    app = EnVivo(a.ip, config, a.puerto_video, a.puerto_control, a.grabar, a.ver, voz=voz).iniciar()
    try:
        while app.paso():
            pass
    except KeyboardInterrupt:
        pass
    finally:
        app.cerrar()


if __name__ == "__main__":
    main()
