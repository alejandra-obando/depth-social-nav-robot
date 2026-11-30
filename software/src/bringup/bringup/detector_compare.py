"""AprilTag 3 vs. centroid detector on the same frames: the maths of ``compare_detectors``, without ROS.

A *station* is one placement of the tag, measured with tape from the camera lens:
forward distance x [m] along the camera axis and sideways offset y [m] (+ = left), or
"nothing" (no tag in view, to count false detections).  For every frame both detectors
run on the same grey image and give one row each; ``summarise`` turns the rows into one
line per station and method, and ``overall`` into the final comparison.
"""

import math
import re
import time

import numpy as np

from perception.apriltag_detector import TagDetector
from perception.camera import Mount
from perception.centroid_detector import CentroidDetector

METHODS = ("apriltag", "centroid")
FRAME_FIELDS = ["time", "station", "true_x", "true_y", "true_dist", "true_deg", "note", "frame", "method",
                "detected", "tag_id", "candidates", "dist", "deg", "cx", "cy", "ms"]
SUMMARY_FIELDS = ["station", "note", "true_dist", "true_deg", "method", "frames", "detected_pct",
                  "dist_mean", "dist_err_cm", "dist_err_pct", "dist_std_cm", "deg_err", "ms_mean", "ms_p95",
                  "ambiguous_pct", "ids_seen"]


def parse_station(text):
    """'1.5' -> (1.5, 0.0, ''); '1.5 0.3 tilted 45' -> (1.5, 0.3, 'tilted 45');
    'nothing ...' / 'nada ...' -> (None, None, note); None if unreadable."""
    t = text.strip().replace(",", ".")
    m = re.match(r"^(nothing|nada|none|-)\b\s*(.*)$", t, re.I)
    if m:
        return None, None, m.group(2).strip()
    m = re.match(r"^(\d+(?:\.\d+)?)(?:\s+(-?\d+(?:\.\d+)?))?\s*(.*)$", t)
    if not m:
        return None
    x = float(m.group(1))
    if not 0.1 <= x <= 15:
        return None
    return x, float(m.group(2) or 0.0), m.group(3).strip()


class Comparer:
    """Both detectors with the same intrinsics; ``run(gray)`` -> one dict per method."""

    def __init__(self, intrinsics, tag_size=0.21, decimate=2.0, min_margin=20.0, ids=(0, 1, 2, 3, 4, 5, 6, 7)):
        lens = Mount.from_angles(0.0, 0.0, 0.0)               # results relative to the lens
        self.april = TagDetector("cam", intrinsics, lens, tag_size=tag_size, ids=ids,
                                 min_margin=min_margin, decimate=decimate)
        self.centroid = CentroidDetector(intrinsics, tag_size=tag_size)
        self.intrinsics = intrinsics

    def run(self, gray):
        t0 = time.perf_counter()
        tags = self.april.detect(gray)
        t1 = time.perf_counter()
        c = self.centroid.detect(gray)
        t2 = time.perf_counter()
        a = dict(method="apriltag", detected=bool(tags), candidates=len(tags), ms=1000 * (t1 - t0))
        if tags:
            best = max(tags, key=lambda o: o.margin)
            k = self.intrinsics
            # Back to pixels, for drawing: optical x = -y, z = x.
            a.update(tag_id=best.tag_id, dist=best.distance, deg=math.degrees(best.bearing),
                     cx=k.cx - k.fx * best.y / best.x, cy=k.cy - k.fy * best.z / best.x)
        b = dict(method="centroid", detected=c is not None, candidates=0 if c is None else c.candidates,
                 ms=1000 * (t2 - t1))
        if c is not None:
            b.update(dist=c.distance, deg=math.degrees(c.bearing), cx=c.cx, cy=c.cy, box=c.box)
        return a, b


def truth(x, y):
    """Tape (forward x, left y) -> (horizontal distance [m], bearing [deg])."""
    if x is None:
        return None, None
    return math.hypot(x, y), math.degrees(math.atan2(y, x))


def _f(v):
    return None if v is None or v == "" else float(v)


def summarise(rows):
    """Rows of the frames CSV (dicts) -> one summary dict per (station, method)."""
    out = []
    keys = []
    for r in rows:
        k = (int(r["station"]), r["method"])
        if k not in keys:
            keys.append(k)
    for st, method in keys:
        rs = [r for r in rows if int(r["station"]) == st and r["method"] == method]
        det = [r for r in rs if str(r["detected"]) in ("True", "true", "1")]
        td, tdeg = _f(rs[0]["true_dist"]), _f(rs[0]["true_deg"])
        s = dict(station=st, note=rs[0]["note"], true_dist=td, true_deg=tdeg, method=method, frames=len(rs),
                 detected_pct=round(100 * len(det) / len(rs), 1))
        ms = np.array([float(r["ms"]) for r in rs])
        s["ms_mean"], s["ms_p95"] = round(float(ms.mean()), 1), round(float(np.percentile(ms, 95)), 1)
        s["ambiguous_pct"] = round(100 * sum(int(r["candidates"] or 0) > 1 for r in rs) / len(rs), 1)
        s["ids_seen"] = " ".join(sorted({str(r["tag_id"]) for r in det if r.get("tag_id") not in (None, "")}))
        if det:
            d = np.array([float(r["dist"]) for r in det])
            g = np.array([float(r["deg"]) for r in det])
            s["dist_mean"] = round(float(d.mean()), 3)
            s["dist_std_cm"] = round(100 * float(d.std()), 1)
            if td is not None:
                s["dist_err_cm"] = round(100 * float(np.mean(np.abs(d - td))), 1)
                s["dist_err_pct"] = round(100 * float(np.mean(np.abs(d - td))) / td, 1)
                s["deg_err"] = round(float(np.mean(np.abs(g - tdeg))), 1)
        out.append(s)
    return out


def overall(summary):
    """Per method: detection rate with the tag in view, false detections without it, errors, time."""
    lines = []
    head = (f"{'method':<9} {'detected':>9} {'false det.':>10} {'dist err':>9} {'dist err':>9} "
            f"{'jitter':>7} {'angle err':>9} {'time':>8}")
    lines.append(head)
    lines.append(f"{'':<9} {'(tag)':>9} {'(no tag)':>10} {'[cm]':>9} {'[%]':>9} {'[cm]':>7} {'[deg]':>9} {'[ms]':>8}")
    for m in METHODS:
        tag = [s for s in summary if s["method"] == m and s["true_dist"] is not None]
        none = [s for s in summary if s["method"] == m and s["true_dist"] is None]

        def avg(rows, k, w="frames"):
            v = [(s[k], s[w]) for s in rows if s.get(k) is not None]
            return None if not v else sum(a * b for a, b in v) / sum(b for _, b in v)

        def fmt(v, n=1):
            return "-" if v is None else f"{v:.{n}f}"

        frames = sum(s["frames"] for s in summary if s["method"] == m) or 1
        lines.append(f"{m:<9} {fmt(avg(tag, 'detected_pct'), 0) + ' %':>9} {fmt(avg(none, 'detected_pct'), 0) + ' %':>10} "
                     f"{fmt(avg(tag, 'dist_err_cm')):>9} {fmt(avg(tag, 'dist_err_pct')):>9} "
                     f"{fmt(avg(tag, 'dist_std_cm')):>7} {fmt(avg(tag, 'deg_err')):>9} "
                     f"{fmt(sum(s['ms_mean'] * s['frames'] for s in summary if s['method'] == m) / frames):>8}")
    return "\n".join(lines)


def station_table(summary):
    lines = [f"{'st':>3} {'tape':>12} {'note':<14} {'method':<9} {'det %':>6} {'dist':>6} {'err cm':>7} "
             f"{'jitter':>7} {'deg err':>7} {'ms':>6} {'ambig %':>7} ids"]
    for s in summary:
        tape = "no tag" if s["true_dist"] is None else f"{s['true_dist']:.2f}m {s['true_deg']:+.0f}°"
        g = lambda k: "-" if s.get(k) is None else f"{s[k]}"  # noqa: E731
        lines.append(f"{s['station']:>3} {tape:>12} {s['note'][:14]:<14} {s['method']:<9} {s['detected_pct']:>6} "
                     f"{g('dist_mean'):>6} {g('dist_err_cm'):>7} {g('dist_std_cm'):>7} {g('deg_err'):>7} "
                     f"{s['ms_mean']:>6} {s['ambiguous_pct']:>7} {s['ids_seen']}")
    return "\n".join(lines)
