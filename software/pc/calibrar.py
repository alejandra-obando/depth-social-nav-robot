"""Calibración guiada de cámaras y tags sobre la imagen TRANSMITIDA (docs/arquitectura_v2.md §10).

    .venv/bin/python calibrar.py [ip_pi]          (antes: cam_streamer corriendo en la Pi)

Muestra la cámara de la Pi con las detecciones. Cada fase dice qué tag mostrar, a qué distancia
y en qué condición de luz. Teclas (con la ventana enfocada):
    ENTER  captura la fase (2 s) y pasa a la siguiente
    s      salta la fase          b  vuelve a la anterior          q  termina y guarda

Distancia = desde el lente de la cámara hasta el centro del tag, con el tag de frente.

En cada cuadro capturado se corren TODAS las variantes (crudo, CLAHE, gamma) sin umbral de margen,
para medir cuál resiste mejor cada condición de luz. Al final escribe en calibracion/<fecha>/:
    mediciones.jsonl   una línea por detección
    calibracion.yaml   escala de distancia por cámara, umbral de margen, alcance por tag, variantes
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

from deteccion import VARIANTES, DetectorTags, Intrinsecos
from protocolo import CAM_C270, CAM_D415
from receptor_video import ReceptorVideo

AQUI = Path(__file__).resolve().parent
DIST = (0.5, 1.0, 1.5, 2.0)
DIST_ESQUINA = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)
CAPTURA_S = 2.0
LUZ = [
    ("tenue", "Apaga la mitad de las luces (o tapa la ventana)"),
    ("contraluz", "Pon el tag delante de una ventana o lámpara (luz detrás del tag)"),
    ("reflejo", "Apunta una linterna o lámpara directo al tag"),
    ("movimiento", "Camina despacio de lado con el tag (sin luz especial)"),
    ("inclinado", "Gira el tag unos 45 grados respecto a la cámara"),
]


def fases(roles) -> list[dict]:
    """Por cámara: cada ID de cada rol a cada distancia, y luego condiciones de luz con un tag."""
    out = []
    for cam, nombre_cam in ((CAM_D415, "D415 (frente)"), (CAM_C270, "C270 (atras)")):
        roles_cam = [r for r in roles.values() if r.camara == cam]
        for r in roles_cam:
            dists = DIST_ESQUINA if r.nombre.startswith("esquina") else DIST
            for i in r.ids:
                for d in dists:
                    out.append(dict(cam=cam, cam_txt=nombre_cam, rol=r.nombre, id=i, dist=d, luz="normal",
                                    txt=f"Muestra el tag {i} ({r.nombre}) a {d:.1f} m, de frente"))
        r0 = roles_cam[0]
        for luz, desc in LUZ:
            out.append(dict(cam=cam, cam_txt=nombre_cam, rol=r0.nombre, id=r0.ids[0], dist=1.5, luz=luz,
                            txt=f"Tag {r0.ids[0]} a 1.5 m. {desc}"))
    return out


def dibujar(img, dets, fase, idx, total, estado, fps):
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for d in dets:
        c = d.esquinas.astype(int)
        color = (0, 220, 0) if d.tag_id == fase["id"] else (0, 160, 255)
        cv2.polylines(vis, [c], True, color, 2)
        cv2.putText(vis, f"id{d.tag_id} {d.distancia:.2f}m m{d.margen:.0f} {d.variante}",
                    tuple(c[0] + [0, -8]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    h = vis.shape[0]
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 58), (0, 0, 0), -1)
    cv2.putText(vis, f"[{idx + 1}/{total}] {fase['cam_txt']}  luz: {fase['luz']}", (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    cv2.putText(vis, fase["txt"], (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.rectangle(vis, (0, h - 24), (vis.shape[1], h), (0, 0, 0), -1)
    cv2.putText(vis, f"{estado}   {fps:.0f} fps   ENTER captura | s salta | b atras | q termina",
                (8, h - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    return vis


def resumir(medidas: list[dict], capturas: list[dict]) -> dict:
    """Escala de distancia por cámara, umbral de margen, alcance por tag y variante por luz.
    `capturas`: una fila por fase capturada (aunque no se viera nada) con su número de cuadros."""
    res: dict = {"generado": datetime.now().isoformat(timespec="seconds"), "camaras": {}, "tags": {}, "luz": {}}

    def cuadros_ok(fase: int, variante: str, margen_min: float = 0.0) -> int:
        return len({x["frame"] for x in medidas if x["fase"] == fase and x["ok_id"]
                    and x["variante"] == variante and x["margen"] >= margen_min})

    # Escala de distancia por cámara: tag pedido, luz normal, crudo.
    for cam, nombre in ((CAM_D415, "d415"), (CAM_C270, "c270")):
        m = [x for x in medidas if x["cam"] == cam and x["luz"] == "normal" and x["ok_id"]
             and x["variante"] == "crudo" and x["dist_est"] > 0]
        if m:
            k = float(np.median([x["dist_real"] / x["dist_est"] for x in m]))
            err = [abs(x["dist_est"] * k - x["dist_real"]) for x in m]
            res["camaras"][nombre] = {"escala_distancia": round(k, 4),
                                      "error_medio_m": round(float(np.mean(err)), 3), "muestras": len(m)}
    # Por tag: tasa de detección y margen p10 por distancia (crudo, luz normal).
    for cap in capturas:
        if cap["luz"] != "normal":
            continue
        vistos = [x["id"] for x in medidas if x["fase"] == cap["fase"] and x["ok_id"]]
        tag = max(set(vistos), key=vistos.count) if vistos else cap["id"]
        t = res["tags"].setdefault(int(tag), {"por_distancia": {}, "alcance_confiable_m": None})
        mg = [x["margen"] for x in medidas if x["fase"] == cap["fase"] and x["ok_id"] and x["variante"] == "crudo"]
        t["por_distancia"][cap["dist"]] = {
            "tasa": round(cuadros_ok(cap["fase"], "crudo") / cap["n"], 2) if cap["n"] else 0.0,
            "margen_p10": round(float(np.percentile(mg, 10)), 1) if mg else None}
    for i, t in res["tags"].items():
        # Tamaño impreso estimado (lado del cuadrado negro) = lado_px * distancia / fx, desde 1 m.
        m = [x for x in medidas if x["id"] == i and x["ok_id"] and x["luz"] == "normal"
             and x["variante"] == "crudo" and x["dist_real"] >= 1.0 and x.get("fx")]
        if m:
            t["tamano_estimado_m"] = round(float(np.median([x["lado_px"] * x["dist_real"] / x["fx"] for x in m])), 4)
            t["camara"] = "d415" if m[0]["cam"] == CAM_D415 else "c270"
        t["alcance_confiable_m"] = max([d for d, f in t["por_distancia"].items() if f["tasa"] >= 0.9], default=None)
    # Umbral de margen: 70 % del peor p10 dentro del alcance confiable (mínimo 10).
    p10 = [f["margen_p10"] for t in res["tags"].values() for d, f in t["por_distancia"].items()
           if f["margen_p10"] is not None and t["alcance_confiable_m"] and d <= t["alcance_confiable_m"]]
    res["margen_min"] = round(max(10.0, 0.7 * min(p10)), 1) if p10 else 20.0
    # Variantes por condición de luz: fracción de cuadros con el tag pedido sobre el umbral.
    for luz in sorted({c["luz"] for c in capturas}):
        caps = [c for c in capturas if c["luz"] == luz]
        n = sum(c["n"] for c in caps)
        res["luz"][luz] = {v: round(sum(cuadros_ok(c["fase"], v, res["margen_min"]) for c in caps) / n, 2)
                           if n else 0.0 for v in VARIANTES}
    return res


def rehacer_resumen(d: Path) -> int:
    roles = DetectorTags().roles
    medidas = [json.loads(l) for l in (d / "mediciones.jsonl").read_text().splitlines() if l.strip()]
    capturas = {}
    for x in medidas:
        x["ok_id"] = x["id"] in roles[x["rol"]].ids  # criterio actual (por rol)
        x.setdefault("fx", 615.7341 if x["cam"] == CAM_D415 else None)  # D415: de fábrica (HELLO)
        capturas[x["fase"]] = dict(fase=x["fase"], cam=x["cam"], id=x["id"], luz=x["luz"], dist=x["dist_real"],
                                   n=x["n_cuadros"])
    res = resumir(medidas, list(capturas.values()))
    (d / "calibracion.yaml").write_text(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
    print(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ip", nargs="?", default="11.11.41.16")
    ap.add_argument("--desde", type=int, default=1, help="empezar en la fase N")
    ap.add_argument("--resumir", metavar="DIR", help="solo rehacer calibracion.yaml desde DIR/mediciones.jsonl")
    a = ap.parse_args()
    if a.resumir:
        return rehacer_resumen(Path(a.resumir))

    det = DetectorTags()
    lista = fases(det.roles)
    salida = AQUI / "calibracion" / datetime.now().strftime("%Y%m%d_%H%M%S")
    salida.mkdir(parents=True, exist_ok=True)
    f_med = open(salida / "mediciones.jsonl", "a", buffering=1)
    medidas: list[dict] = []
    capturas: list[dict] = []

    rx = ReceptorVideo(a.ip).iniciar()
    print(f"Conectando a {a.ip}... resultados en {salida}")
    idx, cam_activa = max(0, a.desde - 1), None
    t_fps, n_fps, fps = time.monotonic(), 0, 0.0
    cv2.namedWindow("calibrar", cv2.WINDOW_NORMAL)
    try:
        while idx < len(lista):
            fase = lista[idx]
            if fase["cam"] != cam_activa:
                cam_activa = fase["cam"]
                rx.seleccionar_camara(1 << cam_activa, 25, 25)
            c = rx.ultimo_cuadro(timeout=0.5)
            if c is None or c.cam_id != cam_activa:
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                continue
            n_fps += 1
            if time.monotonic() - t_fps > 1:
                fps, n_fps, t_fps = n_fps / (time.monotonic() - t_fps), 0, time.monotonic()
            intr = Intrinsecos.de_hello(rx.hello, cam_activa, c.imagen.shape[1], c.imagen.shape[0])
            vivas = list(det.detectar(c.imagen, intr).values())
            cv2.imshow("calibrar", dibujar(c.imagen, vivas, fase, idx, len(lista), "listo", fps))
            k = cv2.waitKey(1) & 0xFF
            if k == ord("q"):
                break
            if k == ord("s"):
                idx += 1
                continue
            if k == ord("b"):
                idx = max(0, idx - 1)
                continue
            if k not in (13, 10):
                continue
            # Captura: todas las variantes, sin umbral de margen (se decide después).
            t0, n = time.monotonic(), 0
            filas = []
            while time.monotonic() - t0 < CAPTURA_S:
                c = rx.ultimo_cuadro(timeout=0.5)
                if c is None or c.cam_id != cam_activa:
                    continue
                n += 1
                for v in VARIANTES:
                    for d in det.detectar_variante(c.imagen, intr, v, margen_min=0.0):
                        filas.append(dict(fase=idx + 1, cam=cam_activa, rol=fase["rol"], id=d.tag_id,
                                          ok_id=d.tag_id in det.roles[fase["rol"]].ids, luz=fase["luz"], dist_real=fase["dist"], fx=round(intr.fx, 2),
                                          dist_est=round(d.distancia, 4), margen=round(d.margen, 1),
                                          lado_px=round(d.lado_px, 1), variante=v, frame=c.frame_id))
                vis = dibujar(c.imagen, list(det.detectar(c.imagen, intr).values()), fase, idx, len(lista),
                              f"CAPTURANDO {CAPTURA_S - (time.monotonic() - t0):.1f}s", fps)
                cv2.imshow("calibrar", vis)
                cv2.waitKey(1)
            for x in filas:
                x["n_cuadros"] = n
                f_med.write(json.dumps(x) + "\n")
            medidas.extend(filas)
            capturas = [c for c in capturas if c["fase"] != idx + 1]  # repetir una fase la reemplaza
            medidas = [x for x in medidas if x["fase"] != idx + 1 or x in filas]
            capturas.append(dict(fase=idx + 1, cam=cam_activa, id=fase["id"], luz=fase["luz"], dist=fase["dist"], n=n))
            ok = len({x["frame"] for x in filas if x["ok_id"] and x["variante"] == "crudo"})
            print(f"fase {idx + 1}: {fase['txt']} -> tag visto en {ok}/{n} cuadros (crudo)")
            idx += 1
    finally:
        rx.cerrar()
        cv2.destroyAllWindows()
        f_med.close()
    if medidas:
        res = resumir(medidas, capturas)
        (salida / "calibracion.yaml").write_text(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
        print(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
        print(f"Guardado en {salida}")
    else:
        print("Sin mediciones.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
