"""Guided calibration of cameras and tags on the TRANSMITTED image (docs/architecture_v2.md §10).

    .venv/bin/python calibrate.py [pi_ip]          (first: cam_streamer running on the Pi)

Shows the Pi camera with the detections. Each phase says which tag to show, at what distance
and in what lighting condition. Keys (with the window focused):
    ENTER  captures the phase (2 s) and moves to the next
    s      skips the phase          b  goes back to the previous one          q  finishes and saves

Distance = from the camera lens to the centre of the tag, with the tag facing the camera.

On every captured frame ALL the variants (raw, CLAHE, gamma) are run without a margin threshold,
to measure which one copes best with each lighting condition. At the end it writes to calibration/<date>/:
    measurements.jsonl   one line per detection
    calibration.yaml     distance scale per camera, margin threshold, range per tag, variants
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

from detection import VARIANTS, Intrinsics, TagDetector
from protocol import CAM_C270, CAM_D415
from video_receiver import VideoReceiver

HERE = Path(__file__).resolve().parent
DIST = (0.5, 1.0, 1.5, 2.0)
CORNER_DIST = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)
CAPTURE_S = 2.0
LIGHT = [
    ("dim", "Switch off half of the lights (or cover the window)"),
    ("backlight", "Put the tag in front of a window or lamp (light behind the tag)"),
    ("glare", "Point a torch or lamp straight at the tag"),
    ("motion", "Walk slowly sideways with the tag (no special lighting)"),
    ("tilted", "Turn the tag about 45 degrees relative to the camera"),
]


def phases(roles) -> list[dict]:
    """Per camera: every ID of every role at every distance, then lighting conditions with one tag."""
    out = []
    for cam, cam_name in ((CAM_D415, "D415 (front)"), (CAM_C270, "C270 (rear)")):
        cam_roles = [r for r in roles.values() if r.camera == cam]
        for r in cam_roles:
            dists = CORNER_DIST if r.name.endswith("corner") else DIST
            for i in r.ids:
                for d in dists:
                    out.append(dict(cam=cam, cam_txt=cam_name, role=r.name, id=i, dist=d, light="normal",
                                    txt=f"Show tag {i} ({r.name}) at {d:.1f} m, facing the camera"))
        r0 = cam_roles[0]
        for light, desc in LIGHT:
            out.append(dict(cam=cam, cam_txt=cam_name, role=r0.name, id=r0.ids[0], dist=1.5, light=light,
                            txt=f"Tag {r0.ids[0]} at 1.5 m. {desc}"))
    return out


def draw(img, dets, phase, idx, total, status, fps):
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for d in dets:
        c = d.corners.astype(int)
        color = (0, 220, 0) if d.tag_id == phase["id"] else (0, 160, 255)
        cv2.polylines(vis, [c], True, color, 2)
        cv2.putText(vis, f"id{d.tag_id} {d.distance:.2f}m m{d.margin:.0f} {d.variant}",
                    tuple(c[0] + [0, -8]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    h = vis.shape[0]
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 58), (0, 0, 0), -1)
    cv2.putText(vis, f"[{idx + 1}/{total}] {phase['cam_txt']}  light: {phase['light']}", (8, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    cv2.putText(vis, phase["txt"], (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.rectangle(vis, (0, h - 24), (vis.shape[1], h), (0, 0, 0), -1)
    cv2.putText(vis, f"{status}   {fps:.0f} fps   ENTER capture | s skip | b back | q finish",
                (8, h - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    return vis


def summarise(measures: list[dict], captures: list[dict]) -> dict:
    """Distance scale per camera, margin threshold, range per tag and variant per lighting.
    `captures`: one row per captured phase (even if nothing was seen) with its number of frames."""
    res: dict = {"generated": datetime.now().isoformat(timespec="seconds"), "cameras": {}, "tags": {}, "light": {}}

    def frames_ok(phase: int, variant: str, min_margin: float = 0.0) -> int:
        return len({x["frame"] for x in measures if x["phase"] == phase and x["ok_id"]
                    and x["variant"] == variant and x["margin"] >= min_margin})

    # Distance scale per camera: requested tag, normal lighting, raw.
    for cam, name in ((CAM_D415, "d415"), (CAM_C270, "c270")):
        m = [x for x in measures if x["cam"] == cam and x["light"] == "normal" and x["ok_id"]
             and x["variant"] == "raw" and x["dist_est"] > 0]
        if m:
            k = float(np.median([x["dist_real"] / x["dist_est"] for x in m]))
            err = [abs(x["dist_est"] * k - x["dist_real"]) for x in m]
            res["cameras"][name] = {"distance_scale": round(k, 4),
                                    "mean_error_m": round(float(np.mean(err)), 3), "samples": len(m)}
    # Per tag: detection rate and p10 margin per distance (raw, normal lighting).
    for cap in captures:
        if cap["light"] != "normal":
            continue
        seen = [x["id"] for x in measures if x["phase"] == cap["phase"] and x["ok_id"]]
        tag = max(set(seen), key=seen.count) if seen else cap["id"]
        t = res["tags"].setdefault(int(tag), {"by_distance": {}, "reliable_range_m": None})
        mg = [x["margin"] for x in measures if x["phase"] == cap["phase"] and x["ok_id"] and x["variant"] == "raw"]
        t["by_distance"][cap["dist"]] = {
            "rate": round(frames_ok(cap["phase"], "raw") / cap["n"], 2) if cap["n"] else 0.0,
            "margin_p10": round(float(np.percentile(mg, 10)), 1) if mg else None}
    for i, t in res["tags"].items():
        # Estimated printed size (side of the black square) = side_px * distance / fx, from 1 m.
        m = [x for x in measures if x["id"] == i and x["ok_id"] and x["light"] == "normal"
             and x["variant"] == "raw" and x["dist_real"] >= 1.0 and x.get("fx")]
        if m:
            t["estimated_size_m"] = round(float(np.median([x["side_px"] * x["dist_real"] / x["fx"] for x in m])), 4)
            t["camera"] = "d415" if m[0]["cam"] == CAM_D415 else "c270"
        t["reliable_range_m"] = max([d for d, f in t["by_distance"].items() if f["rate"] >= 0.9], default=None)
    # Margin threshold: 70 % of the worst p10 within the reliable range (minimum 10).
    p10 = [f["margin_p10"] for t in res["tags"].values() for d, f in t["by_distance"].items()
           if f["margin_p10"] is not None and t["reliable_range_m"] and d <= t["reliable_range_m"]]
    res["min_margin"] = round(max(10.0, 0.7 * min(p10)), 1) if p10 else 20.0
    # Variants per lighting condition: fraction of frames with the requested tag above the threshold.
    for light in sorted({c["light"] for c in captures}):
        caps = [c for c in captures if c["light"] == light]
        n = sum(c["n"] for c in caps)
        res["light"][light] = {v: round(sum(frames_ok(c["phase"], v, res["min_margin"]) for c in caps) / n, 2)
                               if n else 0.0 for v in VARIANTS}
    return res


def redo_summary(d: Path) -> int:
    roles = TagDetector().roles
    measures = [json.loads(l) for l in (d / "measurements.jsonl").read_text().splitlines() if l.strip()]
    captures = {}
    for x in measures:
        x["ok_id"] = x["id"] in roles[x["role"]].ids  # current criterion (by role)
        x.setdefault("fx", 615.7341 if x["cam"] == CAM_D415 else None)  # D415: factory value (HELLO)
        captures[x["phase"]] = dict(phase=x["phase"], cam=x["cam"], id=x["id"], light=x["light"],
                                    dist=x["dist_real"], n=x["n_frames"])
    res = summarise(measures, list(captures.values()))
    (d / "calibration.yaml").write_text(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
    print(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ip", nargs="?", default="11.11.41.16")
    ap.add_argument("--start", type=int, default=1, help="start at phase N")
    ap.add_argument("--summarise", metavar="DIR", help="only redo calibration.yaml from DIR/measurements.jsonl")
    a = ap.parse_args()
    if a.summarise:
        return redo_summary(Path(a.summarise))

    det = TagDetector()
    plan = phases(det.roles)
    out_dir = HERE / "calibration" / datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    f_meas = open(out_dir / "measurements.jsonl", "a", buffering=1)
    measures: list[dict] = []
    captures: list[dict] = []

    rx = VideoReceiver(a.ip).start()
    print(f"Connecting to {a.ip}... results in {out_dir}")
    idx, active_cam = max(0, a.start - 1), None
    t_fps, n_fps, fps = time.monotonic(), 0, 0.0
    cv2.namedWindow("calibrate", cv2.WINDOW_NORMAL)
    try:
        while idx < len(plan):
            phase = plan[idx]
            if phase["cam"] != active_cam:
                active_cam = phase["cam"]
                rx.select_camera(1 << active_cam, 25, 25)
            c = rx.last_frame(timeout=0.5)
            if c is None or c.cam_id != active_cam:
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                continue
            n_fps += 1
            if time.monotonic() - t_fps > 1:
                fps, n_fps, t_fps = n_fps / (time.monotonic() - t_fps), 0, time.monotonic()
            intr = Intrinsics.from_hello(rx.hello, active_cam, c.image.shape[1], c.image.shape[0])
            live = list(det.detect(c.image, intr).values())
            cv2.imshow("calibrate", draw(c.image, live, phase, idx, len(plan), "ready", fps))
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
            # Capture: all the variants, without a margin threshold (decided afterwards).
            t0, n = time.monotonic(), 0
            rows = []
            while time.monotonic() - t0 < CAPTURE_S:
                c = rx.last_frame(timeout=0.5)
                if c is None or c.cam_id != active_cam:
                    continue
                n += 1
                for v in VARIANTS:
                    for d in det.detect_variant(c.image, intr, v, min_margin=0.0):
                        rows.append(dict(phase=idx + 1, cam=active_cam, role=phase["role"], id=d.tag_id,
                                         ok_id=d.tag_id in det.roles[phase["role"]].ids, light=phase["light"],
                                         dist_real=phase["dist"], fx=round(intr.fx, 2),
                                         dist_est=round(d.distance, 4), margin=round(d.margin, 1),
                                         side_px=round(d.side_px, 1), variant=v, frame=c.frame_id))
                vis = draw(c.image, list(det.detect(c.image, intr).values()), phase, idx, len(plan),
                           f"CAPTURING {CAPTURE_S - (time.monotonic() - t0):.1f}s", fps)
                cv2.imshow("calibrate", vis)
                cv2.waitKey(1)
            for x in rows:
                x["n_frames"] = n
                f_meas.write(json.dumps(x) + "\n")
            measures.extend(rows)
            captures = [c for c in captures if c["phase"] != idx + 1]  # repeating a phase replaces it
            measures = [x for x in measures if x["phase"] != idx + 1 or x in rows]
            captures.append(dict(phase=idx + 1, cam=active_cam, id=phase["id"], light=phase["light"],
                                 dist=phase["dist"], n=n))
            ok = len({x["frame"] for x in rows if x["ok_id"] and x["variant"] == "raw"})
            print(f"phase {idx + 1}: {phase['txt']} -> tag seen in {ok}/{n} frames (raw)")
            idx += 1
    finally:
        rx.close()
        cv2.destroyAllWindows()
        f_meas.close()
    if measures:
        res = summarise(measures, captures)
        (out_dir / "calibration.yaml").write_text(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
        print(yaml.safe_dump(res, sort_keys=False, allow_unicode=True))
        print(f"Saved in {out_dir}")
    else:
        print("No measurements.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
