#!/usr/bin/env python3
"""Person tracking, on the PC (docs/architecture_v2.md §8).

  .venv/bin/python follow.py <pi_ip> [--show] [--record DIR]     live (formerly social-nav-v2 on the Pi)
  .venv/bin/python follow.py --replay DIR [--show]               replays a recording without a robot

  --show     window with the image, the tag, the distance, the FSM state and the cmd (q to quit)
  --record   saves frames + STATE + decisions in DIR (empty or new)
  --voice    the robot's phrases are played on this PC (the robot never plays audio)
  --replay   runs the same pipeline over DIR; uses the recorded FSM state (moves nothing)
"""
import argparse
import json
import os
import time

import cv2
import numpy as np

from control_client import ControlClient
from detection import Intrinsics, TagDetector
from pc_voice import PCVoice
from protocol import CAM_C270, CAM_D415, CONTROL_PORT, VIDEO_PORT
from tracking import HERE, ROLE, ROLE_BEHIND, STATE_STALE_S, Follower, Output, load_config
from video_receiver import Frame, VideoReceiver, decode, read_jsonl

REPEATED = ("PERSON_FAR", "CORNER_SEEN", "PERSON_BEHIND", "PERSON_NOT_BEHIND")    # not printed: already in the status line


class Pipeline:
    """Frame + STATE -> detection -> Follower -> (cmd, events). The same live and when replaying."""

    def __init__(self, config, threads: int = 4):
        self.follower = Follower(config)
        self.detector = TagDetector(min_margin=config.min_margin, threads=threads)
        self.last_dets = []

    def process(self, frame: Frame, hello: dict | None, state: dict | None, age: float) -> Output:
        self.last_dets = []
        is_d415 = frame.cam_id == CAM_D415
        has = frame.image is not None
        # The rear camera is looked at while waiting for the person and while guiding them.
        is_rear = (frame.cam_id == CAM_C270 and state is not None
                   and state["fsm"]["state"] in ("WAIT_PERSON", "GUIDE"))
        if has and (is_d415 or is_rear):
            height, width = frame.image.shape
            intr = Intrinsics.from_hello(hello, frame.cam_id, width, height)
            role = ROLE if is_d415 else ROLE_BEHIND
            self.last_dets = self.detector.cascade(frame.image, intr, role)
        tags = {d.tag_id: (d.x, d.z) for d in self.last_dets if d.role == ROLE}
        corners = [(d.tag_id, d.role, d.x, d.z) for d in self.last_dets if is_d415 and d.role != ROLE]
        rear = [d.distance for d in self.last_dets if d.role == ROLE_BEHIND] if is_rear else None
        return self.follower.process(frame.t_capture_ns, tags or None, state, age,
                                     has_image=is_d415 and has, corners=corners, rear=rear)


def visible_camera(state: dict | None) -> int:
    """The camera shown in the window (from WAIT_PERSON on, the rear one)."""
    back = state is not None and state["fsm"]["state"] in ("WAIT_PERSON", "GUIDE", "DONE")
    return CAM_C270 if back else CAM_D415


def draw(img, dets, s: Output, state: dict | None, age: float):
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    for det in dets:
        c = det.corners.astype(int)
        cv2.polylines(vis, [c], True, (0, 220, 0), 2)
        cv2.putText(vis, f"id{det.tag_id} {det.distance:.2f}m m{det.margin:.0f} {det.variant}",
                    (int(c[0][0]), int(c[0][1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 2)
    fsm = state["fsm"] if state else None
    if fsm is None or age > STATE_STALE_S:
        txt, color = "NO ROBOT STATE", (0, 0, 255)
    else:
        txt = f"FSM {fsm['state']} {fsm['t_in_state']:.1f}s" + (" FROZEN" if fsm["frozen"] else "")
        color = (255, 255, 255)
    final = state["final_cmd"] if state else None
    if s.corner is not None:
        txt += f"  corner at {s.corner:.2f} m"
    if s.side:
        txt += "  searching to the " + ("LEFT" if s.side > 0 else "RIGHT")
    lines = [(txt, color), (f"person {s.presence}  mode {s.mode}  "
                            + ("-" if s.distance is None else
                               f"d={s.distance:.2f} m  heading={np.degrees(s.heading):+.0f} deg"), (0, 255, 255)),
             (f"PC cmd  vx={s.vx:+.3f}  w={s.w:+.3f}   " + ("" if final is None else
              f"robot vx={final['vx']:+.3f} w={final['w']:+.3f} ({final['source']})"), (255, 255, 255))]
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 68), (0, 0, 0), -1)
    for i, (t, col) in enumerate(lines):
        cv2.putText(vis, t, (8, 18 + 21 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col, 1)
    return vis


def show(vis, wait_ms: int = 1) -> bool:
    cv2.imshow("tracking", vis)
    return cv2.waitKey(wait_ms) & 0xFF != ord("q")


def status_line(s: Output, state: dict | None) -> str:
    fsm = state["fsm"]["state"] if state else "-"
    d = "-" if s.distance is None else f"{s.distance:.2f}"
    corner = "" if s.corner is None else f" corner={s.corner:.2f}"
    return f"FSM {fsm:6s} person {s.presence:5s} {s.mode:7s} d={d} vx={s.vx:+.3f} w={s.w:+.3f}{corner}"


class Live:
    def __init__(self, ip, config, video_port=VIDEO_PORT, control_port=CONTROL_PORT, record=None,
                 show=False, quiet=False, voice: PCVoice | None = None):
        self.rx = VideoReceiver(ip, video_port, record)
        self.voice = voice
        self.ctl = ControlClient(ip, control_port, record, voice.hear if voice else None)
        self.pipe = Pipeline(config)
        self.show, self.quiet = show, quiet
        self._decisions = open(os.path.join(record, "decisions.jsonl"), "a", buffering=1) if record else None
        self._state = None
        self._t_log = 0.0
        self._n = 0
        self._ms = 0.0

    def start(self):
        self.rx.start()
        self.ctl.start()
        return self

    def step(self, timeout: float = 0.1) -> bool:
        """Processes the most recent frame. False if the user closes the window."""
        c = self.rx.last_frame(timeout)
        now = time.monotonic()
        if c is None:
            if self.show:
                return cv2.waitKey(1) & 0xFF != ord("q")
            if not self.quiet and now - self._t_log > 2.0:
                self._t_log = now
                print("waiting for video...", flush=True)
            return True
        state, age = self.ctl.state()
        t0 = time.perf_counter()
        s = self.pipe.process(c, self.rx.hello, state, age)
        self._ms += (time.perf_counter() - t0) * 1000
        self._n += 1
        for e in s.events:
            self.ctl.send_event(e, c.t_capture_ns, s.data.get(e))
            if not self.quiet and e not in REPEATED:
                print(f"event {e}", flush=True)
        self.ctl.send_cmd(s.vx, s.w, c.t_capture_ns, s.person)
        self._state = state or self._state
        if self._decisions:
            self._decisions.write(json.dumps(_decision(c, s)) + "\n")
        if not self.quiet and now - self._t_log >= 1.0:
            self._t_log = now
            e = self.rx.stats()
            stale = "  NO STATE" if age > STATE_STALE_S else ""
            print(status_line(s, self._state)
                  + f"  | {e['fps']:.0f} fps lat+{e['lat_ms']:.0f} ms det {self._ms / max(self._n, 1):.0f} ms{stale}",
                  flush=True)
            self._n, self._ms = 0, 0.0
        if self.show and c.image is not None and c.cam_id == visible_camera(self._state):
            return show(draw(c.image, self.pipe.last_dets, s, self._state, age))
        return True

    def close(self):
        e, _ = self.ctl.state()
        if e:                               # stop explicitly before closing
            self.ctl.send_cmd(0.0, 0.0, e["t_ns"])
        self.ctl.close()
        self.rx.close()
        if self.voice:
            self.voice.stop()
        if self._decisions:
            self._decisions.close()


def _decision(c: Frame, s: Output) -> dict:
    return {"frame_id": c.frame_id, "t_capture_ns": c.t_capture_ns, "vx": s.vx, "w": s.w, "mode": s.mode,
            "events": s.events, "distance": s.distance, "person": s.person, "data": s.data,
            "corner": s.corner}


def replay(folder: str, config, show_window: bool = False, quiet: bool = False) -> list[dict]:
    """Replays a recording frame by frame. Returns the decisions."""
    frames = sorted(read_jsonl(os.path.join(folder, "frames.jsonl")), key=lambda r: r["t_recv_ns"])
    path = os.path.join(folder, "state.jsonl")
    states = list(read_jsonl(path)) if os.path.exists(path) else []
    if not states and not quiet:
        print("warning: no state.jsonl; without odometry the tracking cannot estimate anything")
    hello = None
    if os.path.exists(os.path.join(folder, "hello.json")):
        with open(os.path.join(folder, "hello.json")) as f:
            hello = json.load(f)
    pipe = Pipeline(config)
    decisions, i, last, t_last, previous, t_log = [], 0, None, 0, None, None
    for r in frames:
        odom = []
        while i < len(states) and states[i]["t_recv_ns"] <= r["t_recv_ns"]:
            last, t_last = states[i]["state"], states[i]["t_recv_ns"]
            odom.extend(last["odom"])
            i += 1
        state = dict(last, odom=odom) if last else None
        age = (r["t_recv_ns"] - t_last) / 1e9 if last else float("inf")
        with open(os.path.join(folder, r["file"]), "rb") as f:
            jpeg = f.read()
        c = Frame(r["cam_id"], r["frame_id"], r["t_capture_ns"], r["t_recv_ns"], jpeg, decode(jpeg))
        s = pipe.process(c, hello, state, age)
        decisions.append(_decision(c, s))
        if not quiet:
            t = (r["t_recv_ns"] - frames[0]["t_recv_ns"]) / 1e9
            for e in s.events:
                if e not in REPEATED:
                    print(f"{t:7.2f}s event {e}")
            if t_log is None or t - t_log >= 1.0:
                t_log = t
                print(f"{t:7.2f}s " + status_line(s, last))
        if show_window and c.image is not None and c.cam_id == visible_camera(last):
            wait = 1 if previous is None else int(min(max((r["t_recv_ns"] - previous) / 1e6, 1), 200))
            if not show(draw(c.image, pipe.last_dets, s, last, age), wait):
                break
        previous = r["t_recv_ns"]
    return decisions


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("ip", nargs="?", help="IP of the Pi")
    ap.add_argument("--video-port", type=int, default=VIDEO_PORT)
    ap.add_argument("--control-port", type=int, default=CONTROL_PORT)
    ap.add_argument("--config", default=str(HERE / "tracking.yaml"))
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--voice", action="store_true")
    ap.add_argument("--record", metavar="DIR")
    ap.add_argument("--replay", metavar="DIR")
    a = ap.parse_args()
    if bool(a.ip) == bool(a.replay):
        ap.error("give the IP of the Pi or --replay DIR (one of the two)")
    config = load_config(a.config)
    if a.replay:
        d = replay(a.replay, config, a.show)
        print(f"{len(d)} frames replayed")
        return
    if a.record and os.path.isdir(a.record) and os.listdir(a.record):
        ap.error(f"{a.record} is not empty: use a new folder")
    voice = PCVoice() if a.voice else None
    app = Live(a.ip, config, a.video_port, a.control_port, a.record, a.show, voice=voice).start()
    try:
        while app.step():
            pass
    except KeyboardInterrupt:
        pass
    finally:
        app.close()


if __name__ == "__main__":
    main()
