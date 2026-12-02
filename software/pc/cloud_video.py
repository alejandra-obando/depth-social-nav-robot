"""Video of the run with the D415 point cloud (built AFTERWARDS, without the robot).

  .venv/bin/python cloud_video.py recordings/cloud_<date> [--cameras recordings/<follow>] [--out X.mp4]

  cloud_<date>  what robot_core recorded on the Pi with `v2.sh start --record-cloud` (fetch it with
                `v2.sh fetch-cloud`): raw depth + pose + LiDAR (robot_core/cloud_recorder.py).
  --cameras     folder of `follow.py --record` from the same run: adds the camera image,
                the followed person and the corners (same Pi clock: it synchronises by itself).

3D view from behind the robot: accumulated cloud (what stops being there is erased, e.g. the person
walking), the current frame's cloud brighter, the LiDAR in red, the trajectory and the floor
grid. At the end, a camera orbit around the whole map. All by hand with numpy + OpenCV.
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
from robot_core.cloud_recorder import read  # noqa: E402
from video_receiver import read_jsonl  # noqa: E402

W, H = 1280, 720
W3D = 880                       # width of the 3D view; on the right, camera + depth + text
VOX = 0.04                      # voxel side of the accumulated map [m]
Z_FLOOR, Z_CEILING = 0.05, 1.9    # heights that go into the cloud (the floor is removed)
MAX_RANGE = 4.0                 # the D415 beyond 4 m is noise
PX_STEP = 2                     # 1 of every 2 depth pixels is used on each axis
STATE_COLOUR = {"FOLLOW": (80, 200, 80), "LOST": (0, 160, 255), "APPROACH": (255, 200, 0),
                "SIGNAL": (255, 120, 255), "GUIDE": (255, 160, 60), "WAIT_PERSON": (0, 200, 255),
                "DYNAMIC_BLOCKED": (60, 60, 255), "DONE": (200, 255, 200)}


# ------------------------------------------------------------------ geometry
def frame_points(r, info):
    """Raw depth -> points (N, 3) in odom."""
    w, h = r["width"], r["height"]
    z = np.frombuffer(r["data"], dtype="<u2").reshape(h, w)[::PX_STEP, ::PX_STEP] * r["scale"]
    fx = (w / 2) / math.tan(math.radians(info["hfov_deg"]) / 2)
    fy = (h / 2) / math.tan(math.radians(info["vfov_deg"]) / 2)
    v, u = np.mgrid[0:h:PX_STEP, 0:w:PX_STEP]
    ok = (z > 0.15) & (z < MAX_RANGE)
    z, u, v = z[ok], u[ok], v[ok]
    right = (u - (w - 1) / 2) * z / fx            # camera: right, down, forward (z)
    up = -(v - (h - 1) / 2) * z / fy
    c = info["camera"]
    p = c["pitch"]
    xb = c["x"] + z * math.cos(p) - up * math.sin(p)       # base_link: x forward, y left, z up
    yb = c["y"] - right
    zb = c["z"] + z * math.sin(p) + up * math.cos(p)
    cy, sy = math.cos(r["yaw"] + c["yaw"]), math.sin(r["yaw"] + c["yaw"])
    pts = np.stack([r["x"] + xb * cy - yb * sy, r["y"] + xb * sy + yb * cy, zb], axis=1)
    return pts[(zb > Z_FLOOR) & (zb < Z_CEILING)]


def lidar_points(r, info, z=0.18):
    n = len(r["ranges"]) // 4
    if n == 0:
        return np.zeros((0, 3))
    rg = np.frombuffer(r["ranges"], dtype="<f4")
    a = r["yaw"] + info["laser"]["yaw"] + r["angle_min"] + np.arange(n) * r["increment"]
    ok = np.isfinite(rg) & (rg > 0.05) & (rg < 8.0)
    lx = info["laser"]["x"]
    sx, sy = r["x"] + lx * math.cos(r["yaw"]), r["y"] + lx * math.sin(r["yaw"])
    return np.stack([sx + rg[ok] * np.cos(a[ok]), sy + rg[ok] * np.sin(a[ok]), np.full(ok.sum(), z)], 1)


class VoxelMap:
    """Voxels seen occupied; those the camera sees empty again (there is something farther away in that
    pixel) are erased little by little: that way the walking person does not leave a trail."""

    def __init__(self, lim):
        self.x0, self.y0 = lim[0] - 5, lim[1] - 5
        self.nx = int((lim[2] - lim[0] + 10) / VOX) + 1
        self.ny = int((lim[3] - lim[1] + 10) / VOX) + 1
        self.nz = int(Z_CEILING / VOX) + 1
        self.cnt = np.zeros((self.nx, self.ny, self.nz), np.int8)
        self._cache = None

    def add(self, pts):
        i = ((pts[:, 0] - self.x0) / VOX).astype(int)
        j = ((pts[:, 1] - self.y0) / VOX).astype(int)
        k = (pts[:, 2] / VOX).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny) & (k >= 0) & (k < self.nz)
        idx = np.unique(np.ravel_multi_index((i[ok], j[ok], k[ok]), self.cnt.shape))
        flat = self.cnt.reshape(-1)
        flat[idx] = np.minimum(flat[idx] + 2, 12)
        self._cache = None

    def erase_seen_free(self, r, info):
        """Projects the active voxels onto the depth image: if the camera sees farther than
        the voxel in that pixel, the voxel is no longer occupied."""
        current = np.flatnonzero(self.cnt.reshape(-1) > 0)
        if current.size == 0:
            return
        i, j, k = np.unravel_index(current, self.cnt.shape)
        P = np.stack([self.x0 + (i + .5) * VOX, self.y0 + (j + .5) * VOX, (k + .5) * VOX], 1)
        c, w, h = info["camera"], r["width"], r["height"]
        yaw = r["yaw"] + c["yaw"]
        dx, dy = P[:, 0] - r["x"], P[:, 1] - r["y"]
        xb = dx * math.cos(yaw) + dy * math.sin(yaw) - c["x"]
        yb = -dx * math.sin(yaw) + dy * math.cos(yaw) - c["y"]
        zb = P[:, 2] - c["z"]
        p = c["pitch"]
        fwd = xb * math.cos(p) + zb * math.sin(p)
        up = -xb * math.sin(p) + zb * math.cos(p)
        fx = (w / 2) / math.tan(math.radians(info["hfov_deg"]) / 2)
        fy = (h / 2) / math.tan(math.radians(info["vfov_deg"]) / 2)
        inside = fwd > 0.2
        u = np.full(fwd.shape, -1)
        v = np.full(fwd.shape, -1)
        u[inside] = np.round((w - 1) / 2 - yb[inside] * fx / fwd[inside]).astype(int)
        v[inside] = np.round((h - 1) / 2 - up[inside] * fy / fwd[inside]).astype(int)
        inside &= (u >= 0) & (u < w) & (v >= 0) & (v < h) & (fwd < MAX_RANGE)
        depth = np.frombuffer(r["data"], dtype="<u2").reshape(h, w)
        d = depth[v[inside], u[inside]] * r["scale"]
        # the measured point is on the same ray, scaled d/fwd: if it is floor, what is in front is free
        z_meas = c["z"] + (fwd[inside] * math.sin(p) + up[inside] * math.cos(p)) * d / fwd[inside]
        free = (d > fwd[inside] + 3 * VOX) | ((d > fwd[inside] + VOX) & (z_meas < Z_FLOOR))   # 0 = no reading
        a = current[inside][free]
        flat = self.cnt.reshape(-1)
        flat[a] = np.maximum(flat[a] - 1, 0)
        self._cache = None

    def points(self):
        if self._cache is None:
            idx = np.flatnonzero(self.cnt.reshape(-1) >= 3)
            i, j, k = np.unravel_index(idx, self.cnt.shape)
            self._cache = np.stack([self.x0 + (i + .5) * VOX, self.y0 + (j + .5) * VOX, (k + .5) * VOX], 1)
        return self._cache


# ------------------------------------------------------------------ virtual camera and drawing
class View:
    def __init__(self, eye, look_at, width=W3D, height=H, hfov=70):
        f = np.asarray(look_at, float) - np.asarray(eye, float)
        f /= np.linalg.norm(f)
        d = np.cross(f, [0, 0, 1.0])
        d /= np.linalg.norm(d)
        self.R = np.stack([d, np.cross(d, f), f])        # right, up, forward
        self.o = np.asarray(eye, float)
        self.f = (width / 2) / math.tan(math.radians(hfov) / 2)
        self.w, self.h = width, height

    def project(self, P):
        q = (P - self.o) @ self.R.T
        ok = q[:, 2] > 0.1
        u = np.full(len(P), -1.0)
        v = np.full(len(P), -1.0)
        u[ok] = self.w / 2 + self.f * q[ok, 0] / q[ok, 2]
        v[ok] = self.h / 2 - self.f * q[ok, 1] / q[ok, 2]
        ok &= (u >= 0) & (u < self.w - 2) & (v >= 0) & (v < self.h - 2)
        return u.astype(int), v.astype(int), q[:, 2], ok


def height_colours(z, brightness=1.0):
    n = np.clip(z / 1.6 * 255, 0, 255).astype(np.uint8).reshape(-1, 1)
    c = cv2.applyColorMap(n, cv2.COLORMAP_TURBO).reshape(-1, 3).astype(float)
    return (c * brightness).astype(np.uint8)


def paint(img, view, P, col, size=2):
    if len(P) == 0:
        return
    u, v, dist, ok = view.project(P)
    if np.ndim(col) == 1:
        col = np.broadcast_to(np.asarray(col, np.uint8), (len(P), 3))
    o = np.argsort(-dist[ok])                            # far to near: what is near ends up on top
    u, v, c = u[ok][o], v[ok][o], col[ok][o]
    for du in range(size):
        for dv in range(size):
            img[v + dv, u + du] = c


def line3d(img, view, P, col, thickness=2):
    u, v, _, ok = view.project(np.asarray(P, float))
    for a in range(len(P) - 1):
        if ok[a] and ok[a + 1]:
            cv2.line(img, (u[a], v[a]), (u[a + 1], v[a + 1]), col, thickness, cv2.LINE_AA)


def floor_grid(lim, step=0.5, fine=0.02):
    x0, y0 = math.floor(lim[0] - 1), math.floor(lim[1] - 1)
    x1, y1 = math.ceil(lim[2] + 1), math.ceil(lim[3] + 1)
    pts = []
    for x in np.arange(x0, x1 + 1e-6, step):
        ys = np.arange(y0, y1, fine)
        pts.append(np.stack([np.full_like(ys, x), ys, np.zeros_like(ys)], 1))
    for y in np.arange(y0, y1 + 1e-6, step):
        xs = np.arange(x0, x1, fine)
        pts.append(np.stack([xs, np.full_like(xs, y), np.zeros_like(xs)], 1))
    return np.concatenate(pts)


def robot3d(img, view, x, y, yaw, col=(255, 255, 255)):
    a = np.linspace(0, 2 * math.pi, 25)
    for z in (0.02, 0.25):
        line3d(img, view, np.stack([x + 0.2 * np.cos(a), y + 0.2 * np.sin(a), np.full_like(a, z)], 1), col, 2)
    line3d(img, view, [(x, y, 0.25), (x + 0.4 * math.cos(yaw), y + 0.4 * math.sin(yaw), 0.25)], (0, 255, 255), 3)


def cylinder(img, view, x, y, col, r=0.18, height=1.6):
    a = np.linspace(0, 2 * math.pi, 19)
    for z in (0.0, height):
        line3d(img, view, np.stack([x + r * np.cos(a), y + r * np.sin(a), np.full_like(a, z)], 1), col, 2)
    for t in a[:-1:3]:
        line3d(img, view, [(x + r * math.cos(t), y + r * math.sin(t), 0), (x + r * math.cos(t), y + r * math.sin(t), height)], col, 1)


def depth_image(r, width=400):
    w, h = r["width"], r["height"]
    z = np.frombuffer(r["data"], dtype="<u2").reshape(h, w) * r["scale"]
    n = np.clip(255 - z / MAX_RANGE * 255, 0, 255).astype(np.uint8)
    c = cv2.applyColorMap(n, cv2.COLORMAP_JET)
    c[z == 0] = 0
    return cv2.resize(c, (width, int(h * width / w)), interpolation=cv2.INTER_NEAREST)


# ------------------------------------------------------------------ PC data (optional)
class PCData:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.frames = {0: [], 1: []}
        for f in read_jsonl(self.folder / "frames.jsonl"):
            self.frames[f["cam_id"]].append((f["t_capture_ns"], f["file"]))
        for c in self.frames.values():
            c.sort()
        self.states = []
        path = self.folder / "state.jsonl"
        if path.exists():
            for rec in read_jsonl(path):
                e = rec["state"]
                self.states.append((e["t_ns"], e))
            self.states.sort(key=lambda a: a[0])
        self._t_states = [a[0] for a in self.states]

    def image(self, t):
        """The most recent frame (from the camera that was active) up to t."""
        best = None
        for cam, lst in self.frames.items():
            i = bisect.bisect_right(lst, (t, "￿")) - 1
            if i >= 0 and t - lst[i][0] < 1.5e9 and (best is None or lst[i][0] > best[0]):
                best = (lst[i][0], lst[i][1], cam)
        if best is None:
            return None, None
        return cv2.imread(str(self.folder / best[1])), ("D415 (front)" if best[2] == 0 else "C270 (rear)")

    def state(self, t):
        i = bisect.bisect_right(self._t_states, t) - 1
        return self.states[i][1] if i >= 0 else None


# ------------------------------------------------------------------ building the video
def text(img, s, xy, scale=0.6, col=(235, 235, 235), g=1):
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), g + 3, cv2.LINE_AA)
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, col, g, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("cloud", help="cloud_<date> folder fetched from the Pi")
    ap.add_argument("--cameras", metavar="DIR", help="folder of follow.py --record from the same run")
    ap.add_argument("--out", help=".mp4 file (by default, inside the cloud folder)")
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--speed", type=float, default=1.0, help="2 = twice as fast as real time")
    ap.add_argument("--no-orbit", action="store_true", help="without the final camera orbit")
    a = ap.parse_args()

    folder = Path(a.cloud)
    info = json.load(open(folder / "info.json"))
    info.setdefault("camera", info.get("camara"))             # recordings made before the translation
    binary = folder / "cloud.bin" if (folder / "cloud.bin").exists() else folder / "nube.bin"
    regs = list(read(str(binary)))
    if not regs:
        sys.exit(f"{binary.name} is empty")
    pc = PCData(a.cameras) if a.cameras else None
    xs = [r["x"] for r in regs]
    ys = [r["y"] for r in regs]
    lim = (min(xs), min(ys), max(xs), max(ys))
    vmap, floor = VoxelMap(lim), floor_grid(lim)
    traj = []
    out = a.out or str(folder / "cloud_run.mp4")
    raw = out + ".tmp.avi"
    vw = cv2.VideoWriter(raw, cv2.VideoWriter_fourcc(*"MJPG"), a.fps, (W, H))
    t0, t1 = regs[0]["t_ns"], regs[-1]["t_ns"]
    dt = int(1e9 * a.speed / a.fps)
    n_frames = int((t1 - t0) / dt) + 1
    print(f"{len(regs)} depth frames, {(t1 - t0) / 1e9:.0f} s -> {n_frames} video frames")

    i_reg, eye, current, lidar = -1, None, np.zeros((0, 3)), np.zeros((0, 3))
    for n in range(n_frames):
        t = t0 + n * dt
        while i_reg + 1 < len(regs) and regs[i_reg + 1]["t_ns"] <= t:   # integrates what arrived up to t
            i_reg += 1
            r = regs[i_reg]
            current = frame_points(r, info)
            vmap.erase_seen_free(r, info)
            vmap.add(current)
            lidar = lidar_points(r, info)
            traj.append((r["x"], r["y"], 0.01))
        r = regs[max(i_reg, 0)]
        rx, ry, yaw = r["x"], r["y"], r["yaw"]

        # chase camera, smoothed so the turns in place do not make you dizzy
        wanted = np.array([rx - 2.3 * math.cos(yaw), ry - 2.3 * math.sin(yaw), 1.7])
        eye = wanted if eye is None else eye + 0.08 * (wanted - eye)
        view = View(eye, (rx + 0.9 * math.cos(yaw), ry + 0.9 * math.sin(yaw), 0.3))
        img = np.full((H, W, 3), 18, np.uint8)
        v3 = img[:, :W3D]
        paint(v3, view, floor, np.array([55, 55, 55], np.uint8), 1)
        mp = vmap.points()
        paint(v3, view, mp, height_colours(mp[:, 2], 0.75), 2)
        paint(v3, view, current, height_colours(current[:, 2], 1.0), 2)
        paint(v3, view, lidar, np.array([60, 60, 255], np.uint8), 3)
        if len(traj) > 1:
            line3d(v3, view, traj, (255, 220, 0), 2)
        est = pc.state(t) if pc else None
        if est:
            if est.get("person"):
                cylinder(v3, view, est["person"]["x"], est["person"]["y"], (120, 255, 120))
            for key in ("start", "far"):
                q = (est.get("corners") or {}).get(key)
                if q:
                    line3d(v3, view, [(q[0], q[1], 0), (q[0], q[1], 1.2)], (255, 0, 255), 4)
        robot3d(v3, view, rx, ry, yaw)

        # right column
        x0 = W3D + 0
        row = 0
        if pc:
            cam, name = pc.image(t)
            if cam is not None:
                cam = cv2.resize(cam, (W - W3D, int(cam.shape[0] * (W - W3D) / cam.shape[1])))
                img[:cam.shape[0], x0:] = cam
                text(img, name, (x0 + 8, 22), 0.55)
                row = cam.shape[0]
        dimg = depth_image(r, W - W3D)
        img[row:row + dimg.shape[0], x0:] = dimg
        text(img, "D415 depth", (x0 + 8, row + 22), 0.55)
        row += dimg.shape[0] + 34
        state = (est["fsm"]["state"] if est else r["state"]) or "-"
        text(img, state, (x0 + 12, row), 1.0, STATE_COLOUR.get(state, (235, 235, 235)), 2)
        s = (t - t0) / 1e9
        text(img, f"t = {int(s // 60)}:{s % 60:04.1f}", (x0 + 12, row + 34))
        text(img, f"x = {rx:5.2f} m   y = {ry:5.2f} m", (x0 + 12, row + 62))
        text(img, f"cloud: {len(mp)} voxels of {VOX * 100:.0f} cm", (x0 + 12, row + 90))
        text(img, "D415 point cloud + LiDAR (red) + trajectory", (12, 28), 0.65)
        vw.write(img)
        if n % 100 == 0:
            print(f"  {n}/{n_frames}", end="\r", flush=True)

    if not a.no_orbit:                                # 8 s orbit around the whole map
        cx, cy = (lim[0] + lim[2]) / 2, (lim[1] + lim[3]) / 2
        radius = max(lim[2] - lim[0], lim[3] - lim[1]) / 2 + 3.0
        mp = vmap.points()
        col = height_colours(mp[:, 2])
        for n in range(8 * a.fps):
            ang = math.atan2(eye[1] - cy, eye[0] - cx) + 2 * math.pi * n / (8 * a.fps)
            view = View((cx + radius * math.cos(ang), cy + radius * math.sin(ang), radius * 0.7), (cx, cy, 0.2),
                          width=W, hfov=65)
            img = np.full((H, W, 3), 18, np.uint8)
            paint(img, view, floor, np.array([55, 55, 55], np.uint8), 1)
            paint(img, view, mp, col, 2)
            line3d(img, view, traj, (255, 220, 0), 2)
            robot3d(img, view, rx, ry, yaw)
            text(img, "Full map of the run", (12, 28), 0.8)
            vw.write(img)
    vw.release()

    if shutil.which("ffmpeg"):                          # H.264: opens in any player
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", raw, "-c:v", "libx264", "-pix_fmt",
                        "yuv420p", "-crf", "20", out], check=True)
        os.remove(raw)
    else:
        os.replace(raw, out.rsplit(".", 1)[0] + ".avi")
        out = out.rsplit(".", 1)[0] + ".avi"
    print(f"\ndone: {out}")


if __name__ == "__main__":
    main()
