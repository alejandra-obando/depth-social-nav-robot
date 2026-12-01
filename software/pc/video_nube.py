"""Video del recorrido con la nube de puntos de la D415 (se arma DESPUÉS, sin el robot).

  .venv/bin/python video_nube.py grabaciones/nube_<fecha> [--camaras grabaciones/<seguir>] [--salida X.mp4]

  nube_<fecha>  lo que grabó robot_core en la Pi con `v2.sh start --grabar-nube` (traer con
                `v2.sh traer-nube`): profundidad cruda + pose + LiDAR (robot_core/grabador_nube.py).
  --camaras     carpeta de `seguir.py --grabar` de la misma corrida: añade la imagen de la cámara,
                la persona seguida y las esquinas (mismo reloj de la Pi: se sincroniza solo).

Vista 3D por detrás del robot: nube acumulada (se borra lo que deja de estar, p. ej. la persona
caminando), la nube del cuadro actual más brillante, el LiDAR en rojo, la trayectoria y la grilla
del piso. Al final, una vuelta de cámara alrededor de todo el mapa. Todo a mano con numpy + OpenCV.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from robot_core.grabador_nube import leer  # noqa: E402

W, H = 1280, 720
W3D = 880                       # ancho de la vista 3D; a la derecha, cámara + profundidad + texto
VOX = 0.04                      # lado del vóxel del mapa acumulado [m]
Z_SUELO, Z_TECHO = 0.05, 1.9    # alturas que entran a la nube (se quita el piso)
RANGO_MAX = 4.0                 # la D415 a más de 4 m es ruido
PASO_PX = 2                     # se usa 1 de cada 2 píxeles de profundidad en cada eje
COLOR_ESTADO = {"FOLLOW": (80, 200, 80), "LOST": (0, 160, 255), "APPROACH": (255, 200, 0),
                "SIGNAL": (255, 120, 255), "GUIDE": (255, 160, 60), "WAIT_PERSON": (0, 200, 255),
                "BLOQUEADO_DINAMICO": (60, 60, 255), "DONE": (200, 255, 200)}


# ------------------------------------------------------------------ geometría
def puntos_cuadro(r, info):
    """Profundidad cruda -> puntos (N, 3) en odom."""
    w, h = r["ancho"], r["alto"]
    z = np.frombuffer(r["datos"], dtype="<u2").reshape(h, w)[::PASO_PX, ::PASO_PX] * r["escala"]
    fx = (w / 2) / math.tan(math.radians(info["hfov_deg"]) / 2)
    fy = (h / 2) / math.tan(math.radians(info["vfov_deg"]) / 2)
    v, u = np.mgrid[0:h:PASO_PX, 0:w:PASO_PX]
    ok = (z > 0.15) & (z < RANGO_MAX)
    z, u, v = z[ok], u[ok], v[ok]
    der = (u - (w - 1) / 2) * z / fx            # cámara: derecha, abajo, adelante (z)
    arr = -(v - (h - 1) / 2) * z / fy
    c = info["camara"]
    p = c["pitch"]
    xb = c["x"] + z * math.cos(p) - arr * math.sin(p)       # base_link: x adelante, y izquierda, z arriba
    yb = c["y"] - der
    zb = c["z"] + z * math.sin(p) + arr * math.cos(p)
    cy, sy = math.cos(r["yaw"] + c["yaw"]), math.sin(r["yaw"] + c["yaw"])
    pts = np.stack([r["x"] + xb * cy - yb * sy, r["y"] + xb * sy + yb * cy, zb], axis=1)
    return pts[(zb > Z_SUELO) & (zb < Z_TECHO)]


def puntos_lidar(r, info, z=0.18):
    n = len(r["rangos"]) // 4
    if n == 0:
        return np.zeros((0, 3))
    rg = np.frombuffer(r["rangos"], dtype="<f4")
    a = r["yaw"] + info["laser"]["yaw"] + r["angulo_min"] + np.arange(n) * r["incremento"]
    ok = np.isfinite(rg) & (rg > 0.05) & (rg < 8.0)
    lx = info["laser"]["x"]
    sx, sy = r["x"] + lx * math.cos(r["yaw"]), r["y"] + lx * math.sin(r["yaw"])
    return np.stack([sx + rg[ok] * np.cos(a[ok]), sy + rg[ok] * np.sin(a[ok]), np.full(ok.sum(), z)], 1)


class Mapa:
    """Vóxeles vistos ocupados; los que la cámara vuelve a ver vacíos (hay algo más lejos en ese
    píxel) se borran poco a poco: así la persona caminando no deja una estela."""

    def __init__(self, lim):
        self.x0, self.y0 = lim[0] - 5, lim[1] - 5
        self.nx = int((lim[2] - lim[0] + 10) / VOX) + 1
        self.ny = int((lim[3] - lim[1] + 10) / VOX) + 1
        self.nz = int(Z_TECHO / VOX) + 1
        self.cnt = np.zeros((self.nx, self.ny, self.nz), np.int8)
        self._cache = None

    def sumar(self, pts):
        i = ((pts[:, 0] - self.x0) / VOX).astype(int)
        j = ((pts[:, 1] - self.y0) / VOX).astype(int)
        k = (pts[:, 2] / VOX).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny) & (k >= 0) & (k < self.nz)
        idx = np.unique(np.ravel_multi_index((i[ok], j[ok], k[ok]), self.cnt.shape))
        plano = self.cnt.reshape(-1)
        plano[idx] = np.minimum(plano[idx] + 2, 12)
        self._cache = None

    def borrar_vistos_libres(self, r, info):
        """Proyecta los vóxeles activos en la imagen de profundidad: si la cámara ve más lejos
        que el vóxel en ese píxel, el vóxel ya no está ocupado."""
        act = np.flatnonzero(self.cnt.reshape(-1) > 0)
        if act.size == 0:
            return
        i, j, k = np.unravel_index(act, self.cnt.shape)
        P = np.stack([self.x0 + (i + .5) * VOX, self.y0 + (j + .5) * VOX, (k + .5) * VOX], 1)
        c, w, h = info["camara"], r["ancho"], r["alto"]
        yaw = r["yaw"] + c["yaw"]
        dx, dy = P[:, 0] - r["x"], P[:, 1] - r["y"]
        xb = dx * math.cos(yaw) + dy * math.sin(yaw) - c["x"]
        yb = -dx * math.sin(yaw) + dy * math.cos(yaw) - c["y"]
        zb = P[:, 2] - c["z"]
        p = c["pitch"]
        adel = xb * math.cos(p) + zb * math.sin(p)
        arr = -xb * math.sin(p) + zb * math.cos(p)
        fx = (w / 2) / math.tan(math.radians(info["hfov_deg"]) / 2)
        fy = (h / 2) / math.tan(math.radians(info["vfov_deg"]) / 2)
        en = adel > 0.2
        u = np.full(adel.shape, -1)
        v = np.full(adel.shape, -1)
        u[en] = np.round((w - 1) / 2 - yb[en] * fx / adel[en]).astype(int)
        v[en] = np.round((h - 1) / 2 - arr[en] * fy / adel[en]).astype(int)
        en &= (u >= 0) & (u < w) & (v >= 0) & (v < h) & (adel < RANGO_MAX)
        prof = np.frombuffer(r["datos"], dtype="<u2").reshape(h, w)
        d = prof[v[en], u[en]] * r["escala"]
        # el punto medido está sobre el mismo rayo, escalado d/adel: si es piso, lo de adelante está libre
        z_med = c["z"] + (adel[en] * math.sin(p) + arr[en] * math.cos(p)) * d / adel[en]
        libre = (d > adel[en] + 3 * VOX) | ((d > adel[en] + VOX) & (z_med < Z_SUELO))   # 0 = sin lectura
        a = act[en][libre]
        plano = self.cnt.reshape(-1)
        plano[a] = np.maximum(plano[a] - 1, 0)
        self._cache = None

    def puntos(self):
        if self._cache is None:
            idx = np.flatnonzero(self.cnt.reshape(-1) >= 3)
            i, j, k = np.unravel_index(idx, self.cnt.shape)
            self._cache = np.stack([self.x0 + (i + .5) * VOX, self.y0 + (j + .5) * VOX, (k + .5) * VOX], 1)
        return self._cache


# ------------------------------------------------------------------ cámara virtual y dibujo
class Vista:
    def __init__(self, ojo, mira, ancho=W3D, alto=H, hfov=70):
        f = np.asarray(mira, float) - np.asarray(ojo, float)
        f /= np.linalg.norm(f)
        d = np.cross(f, [0, 0, 1.0])
        d /= np.linalg.norm(d)
        self.R = np.stack([d, np.cross(d, f), f])        # derecha, arriba, adelante
        self.o = np.asarray(ojo, float)
        self.f = (ancho / 2) / math.tan(math.radians(hfov) / 2)
        self.w, self.h = ancho, alto

    def proyectar(self, P):
        q = (P - self.o) @ self.R.T
        ok = q[:, 2] > 0.1
        u = np.full(len(P), -1.0)
        v = np.full(len(P), -1.0)
        u[ok] = self.w / 2 + self.f * q[ok, 0] / q[ok, 2]
        v[ok] = self.h / 2 - self.f * q[ok, 1] / q[ok, 2]
        ok &= (u >= 0) & (u < self.w - 2) & (v >= 0) & (v < self.h - 2)
        return u.astype(int), v.astype(int), q[:, 2], ok


def colores_altura(z, brillo=1.0):
    n = np.clip(z / 1.6 * 255, 0, 255).astype(np.uint8).reshape(-1, 1)
    c = cv2.applyColorMap(n, cv2.COLORMAP_TURBO).reshape(-1, 3).astype(float)
    return (c * brillo).astype(np.uint8)


def pintar(img, vista, P, col, tam=2):
    if len(P) == 0:
        return
    u, v, dist, ok = vista.proyectar(P)
    if np.ndim(col) == 1:
        col = np.broadcast_to(np.asarray(col, np.uint8), (len(P), 3))
    o = np.argsort(-dist[ok])                            # de lejos a cerca: lo cercano queda encima
    u, v, c = u[ok][o], v[ok][o], col[ok][o]
    for du in range(tam):
        for dv in range(tam):
            img[v + dv, u + du] = c


def linea3d(img, vista, P, col, grosor=2):
    u, v, _, ok = vista.proyectar(np.asarray(P, float))
    for a in range(len(P) - 1):
        if ok[a] and ok[a + 1]:
            cv2.line(img, (u[a], v[a]), (u[a + 1], v[a + 1]), col, grosor, cv2.LINE_AA)


def grilla(lim, paso=0.5, fino=0.02):
    x0, y0 = math.floor(lim[0] - 1), math.floor(lim[1] - 1)
    x1, y1 = math.ceil(lim[2] + 1), math.ceil(lim[3] + 1)
    pts = []
    for x in np.arange(x0, x1 + 1e-6, paso):
        ys = np.arange(y0, y1, fino)
        pts.append(np.stack([np.full_like(ys, x), ys, np.zeros_like(ys)], 1))
    for y in np.arange(y0, y1 + 1e-6, paso):
        xs = np.arange(x0, x1, fino)
        pts.append(np.stack([xs, np.full_like(xs, y), np.zeros_like(xs)], 1))
    return np.concatenate(pts)


def robot3d(img, vista, x, y, yaw, col=(255, 255, 255)):
    a = np.linspace(0, 2 * math.pi, 25)
    for z in (0.02, 0.25):
        linea3d(img, vista, np.stack([x + 0.2 * np.cos(a), y + 0.2 * np.sin(a), np.full_like(a, z)], 1), col, 2)
    linea3d(img, vista, [(x, y, 0.25), (x + 0.4 * math.cos(yaw), y + 0.4 * math.sin(yaw), 0.25)], (0, 255, 255), 3)


def cilindro(img, vista, x, y, col, r=0.18, alto=1.6):
    a = np.linspace(0, 2 * math.pi, 19)
    for z in (0.0, alto):
        linea3d(img, vista, np.stack([x + r * np.cos(a), y + r * np.sin(a), np.full_like(a, z)], 1), col, 2)
    for t in a[:-1:3]:
        linea3d(img, vista, [(x + r * math.cos(t), y + r * math.sin(t), 0), (x + r * math.cos(t), y + r * math.sin(t), alto)], col, 1)


def imagen_profundidad(r, ancho=400):
    w, h = r["ancho"], r["alto"]
    z = np.frombuffer(r["datos"], dtype="<u2").reshape(h, w) * r["escala"]
    n = np.clip(255 - z / RANGO_MAX * 255, 0, 255).astype(np.uint8)
    c = cv2.applyColorMap(n, cv2.COLORMAP_JET)
    c[z == 0] = 0
    return cv2.resize(c, (ancho, int(h * ancho / w)), interpolation=cv2.INTER_NEAREST)


# ------------------------------------------------------------------ datos del PC (opcionales)
class DatosPC:
    def __init__(self, carpeta):
        self.carpeta = Path(carpeta)
        self.cuadros = {0: [], 1: []}
        for l in open(self.carpeta / "frames.jsonl"):
            f = json.loads(l)
            self.cuadros[f["cam_id"]].append((f["t_captura_ns"], f["archivo"]))
        for c in self.cuadros.values():
            c.sort()
        self.estados = []
        ruta = self.carpeta / "state.jsonl"
        if ruta.exists():
            for l in open(ruta):
                e = json.loads(l)["estado"]
                self.estados.append((e["t_ns"], e))
            self.estados.sort(key=lambda a: a[0])
        self._t_est = [a[0] for a in self.estados]

    def imagen(self, t):
        """El cuadro más reciente (de la cámara que estaba activa) hasta t."""
        mejor = None
        for cam, lista in self.cuadros.items():
            i = bisect.bisect_right(lista, (t, "￿")) - 1
            if i >= 0 and t - lista[i][0] < 1.5e9 and (mejor is None or lista[i][0] > mejor[0]):
                mejor = (lista[i][0], lista[i][1], cam)
        if mejor is None:
            return None, None
        return cv2.imread(str(self.carpeta / mejor[1])), ("D415 (frente)" if mejor[2] == 0 else "C270 (atras)")

    def estado(self, t):
        i = bisect.bisect_right(self._t_est, t) - 1
        return self.estados[i][1] if i >= 0 else None


# ------------------------------------------------------------------ armado del video
def texto(img, s, xy, esc=0.6, col=(235, 235, 235), g=1):
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, esc, (0, 0, 0), g + 3, cv2.LINE_AA)
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, esc, col, g, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("nube", help="carpeta nube_<fecha> traída de la Pi")
    ap.add_argument("--camaras", metavar="DIR", help="carpeta de seguir.py --grabar de la misma corrida")
    ap.add_argument("--salida", help="archivo .mp4 (por defecto, dentro de la carpeta de la nube)")
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--velocidad", type=float, default=1.0, help="2 = el doble de rápido que la realidad")
    ap.add_argument("--sin-vuelta", action="store_true", help="sin la vuelta de cámara final")
    a = ap.parse_args()

    carpeta = Path(a.nube)
    info = json.load(open(carpeta / "info.json"))
    regs = list(leer(str(carpeta / "nube.bin")))
    if not regs:
        sys.exit("nube.bin vacío")
    pc = DatosPC(a.camaras) if a.camaras else None
    xs = [r["x"] for r in regs]
    ys = [r["y"] for r in regs]
    lim = (min(xs), min(ys), max(xs), max(ys))
    mapa, suelo = Mapa(lim), grilla(lim)
    tray = []
    salida = a.salida or str(carpeta / "recorrido_nube.mp4")
    crudo = salida + ".tmp.avi"
    vw = cv2.VideoWriter(crudo, cv2.VideoWriter_fourcc(*"MJPG"), a.fps, (W, H))
    t0, t1 = regs[0]["t_ns"], regs[-1]["t_ns"]
    dt = int(1e9 * a.velocidad / a.fps)
    n_cuadros = int((t1 - t0) / dt) + 1
    print(f"{len(regs)} cuadros de profundidad, {(t1 - t0) / 1e9:.0f} s -> {n_cuadros} cuadros de video")

    i_reg, ojo, act, lidar = -1, None, np.zeros((0, 3)), np.zeros((0, 3))
    for n in range(n_cuadros):
        t = t0 + n * dt
        while i_reg + 1 < len(regs) and regs[i_reg + 1]["t_ns"] <= t:   # integra lo que llegó hasta t
            i_reg += 1
            r = regs[i_reg]
            act = puntos_cuadro(r, info)
            mapa.borrar_vistos_libres(r, info)
            mapa.sumar(act)
            lidar = puntos_lidar(r, info)
            tray.append((r["x"], r["y"], 0.01))
        r = regs[max(i_reg, 0)]
        rx, ry, yaw = r["x"], r["y"], r["yaw"]

        # cámara de persecución, suavizada para que no maree en los giros en el sitio
        quiere = np.array([rx - 2.3 * math.cos(yaw), ry - 2.3 * math.sin(yaw), 1.7])
        ojo = quiere if ojo is None else ojo + 0.08 * (quiere - ojo)
        vista = Vista(ojo, (rx + 0.9 * math.cos(yaw), ry + 0.9 * math.sin(yaw), 0.3))
        img = np.full((H, W, 3), 18, np.uint8)
        v3 = img[:, :W3D]
        pintar(v3, vista, suelo, np.array([55, 55, 55], np.uint8), 1)
        mp = mapa.puntos()
        pintar(v3, vista, mp, colores_altura(mp[:, 2], 0.75), 2)
        pintar(v3, vista, act, colores_altura(act[:, 2], 1.0), 2)
        pintar(v3, vista, lidar, np.array([60, 60, 255], np.uint8), 3)
        if len(tray) > 1:
            linea3d(v3, vista, tray, (255, 220, 0), 2)
        est = pc.estado(t) if pc else None
        if est:
            if est.get("persona"):
                cilindro(v3, vista, est["persona"]["x"], est["persona"]["y"], (120, 255, 120))
            for clave in ("inicio", "lejana"):
                q = (est.get("esquinas") or {}).get(clave)
                if q:
                    linea3d(v3, vista, [(q[0], q[1], 0), (q[0], q[1], 1.2)], (255, 0, 255), 4)
        robot3d(v3, vista, rx, ry, yaw)

        # columna derecha
        x0 = W3D + 0
        fila = 0
        if pc:
            cam, nombre = pc.imagen(t)
            if cam is not None:
                cam = cv2.resize(cam, (W - W3D, int(cam.shape[0] * (W - W3D) / cam.shape[1])))
                img[:cam.shape[0], x0:] = cam
                texto(img, nombre, (x0 + 8, 22), 0.55)
                fila = cam.shape[0]
        dimg = imagen_profundidad(r, W - W3D)
        img[fila:fila + dimg.shape[0], x0:] = dimg
        texto(img, "profundidad D415", (x0 + 8, fila + 22), 0.55)
        fila += dimg.shape[0] + 34
        estado = (est["fsm"]["estado"] if est else r["estado"]) or "-"
        texto(img, estado, (x0 + 12, fila), 1.0, COLOR_ESTADO.get(estado, (235, 235, 235)), 2)
        s = (t - t0) / 1e9
        texto(img, f"t = {int(s // 60)}:{s % 60:04.1f}", (x0 + 12, fila + 34))
        texto(img, f"x = {rx:5.2f} m   y = {ry:5.2f} m", (x0 + 12, fila + 62))
        texto(img, f"nube: {len(mp)} voxeles de {VOX * 100:.0f} cm", (x0 + 12, fila + 90))
        texto(img, "Nube de puntos D415 + LiDAR (rojo) + trayectoria", (12, 28), 0.65)
        vw.write(img)
        if n % 100 == 0:
            print(f"  {n}/{n_cuadros}", end="\r", flush=True)

    if not a.sin_vuelta:                                # vuelta de 8 s alrededor de todo el mapa
        cx, cy = (lim[0] + lim[2]) / 2, (lim[1] + lim[3]) / 2
        radio = max(lim[2] - lim[0], lim[3] - lim[1]) / 2 + 3.0
        mp = mapa.puntos()
        col = colores_altura(mp[:, 2])
        for n in range(8 * a.fps):
            ang = math.atan2(ojo[1] - cy, ojo[0] - cx) + 2 * math.pi * n / (8 * a.fps)
            vista = Vista((cx + radio * math.cos(ang), cy + radio * math.sin(ang), radio * 0.7), (cx, cy, 0.2),
                          ancho=W, hfov=65)
            img = np.full((H, W, 3), 18, np.uint8)
            pintar(img, vista, suelo, np.array([55, 55, 55], np.uint8), 1)
            pintar(img, vista, mp, col, 2)
            linea3d(img, vista, tray, (255, 220, 0), 2)
            robot3d(img, vista, rx, ry, yaw)
            texto(img, "Mapa completo del recorrido", (12, 28), 0.8)
            vw.write(img)
    vw.release()

    if shutil.which("ffmpeg"):                          # H.264: abre en cualquier reproductor
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", crudo, "-c:v", "libx264", "-pix_fmt",
                        "yuv420p", "-crf", "20", salida], check=True)
        os.remove(crudo)
    else:
        os.replace(crudo, salida.rsplit(".", 1)[0] + ".avi")
        salida = salida.rsplit(".", 1)[0] + ".avi"
    print(f"\nlisto: {salida}")


if __name__ == "__main__":
    main()
