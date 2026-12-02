"""Compares AprilTag 3 with the centroid detector on the same camera frames, and saves everything.

On the Pi (cameras running, ROS):

    ros2 run bringup compare_detectors --source front      # D415 colour (d415/color/image_raw)
    ros2 run bringup compare_detectors --source rear       # C270 (c270/image_raw)

On a PC without ROS, with a camera plugged in by USB (or a video file):

    cd software && PYTHONPATH=src/perception:src/bringup python3 -m bringup.compare_detectors --camera 0 --fovy 42

At the prompt, one line per *station* (tag placement), measured with tape from the camera lens:

    1.5            tag 1.5 m straight ahead
    2 0.4          2 m ahead, 0.4 m to the left (-0.4 = right)
    1 0 tilted 45  anything after the numbers is a note saved with the data
    nothing        no tag in view (counts false detections); a note may follow
    r              table so far          q   finish (also Ctrl+D)

For every station both detectors run on the next --frames frames (same image for both).
Saved in ~/detection/compare_<date>/:
    frames.csv    one row per frame and method
    summary.csv   one row per station and method
    summary.txt   the tables printed at the end
    st<NN>.jpg    one annotated frame per station (green = AprilTag, red = centroid)
"""

import argparse
import csv
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from perception.camera import Intrinsics

from .detector_compare import (FRAME_FIELDS, SUMMARY_FIELDS, Comparer, overall, parse_station,
                               station_table, summarise, truth)

TOPICS = {"front": ("d415/color/image_raw", "d415/color/camera_info", 42.0),
          "rear": ("c270/image_raw", "c270/camera_info", 34.7)}


# --- frame sources: next(gray) and intrinsics ------------------------------------------------
class CvSource:
    """OpenCV camera index or video file."""

    def __init__(self, what, fovy):
        self.cap = cv2.VideoCapture(int(what) if str(what).isdigit() else what)
        ok, frame = self.cap.read()
        if not ok:
            sys.exit(f"cannot read from {what}")
        h, w = frame.shape[:2]
        self.intrinsics = Intrinsics.from_fov(w, h, fovy)
        self.name = f"opencv {what} {w}x{h}"
        self.live = str(what).isdigit()

    def flush(self):
        """A live camera keeps a few old frames: drop them so a station starts with fresh ones."""
        for _ in range(5 if self.live else 0):
            self.cap.grab()

    def next(self):
        ok, frame = self.cap.read()
        if not ok:
            return None
        return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame

    def close(self):
        self.cap.release()


class RosSource:
    """sensor_msgs/Image topic; intrinsics from camera_info (fovy if uncalibrated)."""

    def __init__(self, image_topic, info_topic, fovy):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        from .social_nav_node import image_to_gray
        self._to_gray, self._rclpy = image_to_gray, rclpy
        rclpy.init()
        self.node = rclpy.create_node("compare_detectors")
        self.msg, self.count, self.intrinsics = None, 0, None
        self._cond = threading.Condition()

        def on_image(m):
            with self._cond:
                self.msg, self.count = m, self.count + 1
                self._cond.notify_all()

        def on_info(m):
            if self.intrinsics is None:
                K = list(m.k)
                self.intrinsics = (Intrinsics(K[0], K[4], K[2], K[5], m.width, m.height) if K[0] > 0
                                   else Intrinsics.from_fov(m.width, m.height, fovy))
                print(f"camera_info: fx = {self.intrinsics.fx:.1f} px"
                      + ("" if K[0] > 0 else f" (uncalibrated: from fovy {fovy} deg)"))

        self.node.create_subscription(Image, image_topic, on_image, qos_profile_sensor_data)
        self.node.create_subscription(CameraInfo, info_topic, on_info, qos_profile_sensor_data)
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()
        t0 = time.monotonic()
        while (self.intrinsics is None or self.msg is None) and time.monotonic() - t0 < 10:
            time.sleep(0.1)
        if self.msg is None:
            sys.exit(f"no image on {image_topic} in 10 s: is the camera launched? (source ~/wallens/scripts/ros-env.sh)")
        if self.intrinsics is None:
            self.intrinsics = Intrinsics.from_fov(self.msg.width, self.msg.height, fovy)
            print(f"no camera_info on {info_topic}: using fovy {fovy} deg")
        self.name = f"{image_topic} {self.msg.width}x{self.msg.height}"

    def next(self):
        """The next new frame (waits for it)."""
        with self._cond:
            seen = self.count
            if not self._cond.wait_for(lambda: self.count > seen, timeout=2.0):
                return None
            msg = self.msg
        return self._to_gray(msg)

    def close(self):
        self.node.destroy_node()
        self._rclpy.try_shutdown()


# --- drawing -----------------------------------------------------------------------------
def annotate(gray, a, b, label):
    img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if b.get("box") is not None:
        cv2.polylines(img, [np.int32(b["box"])], True, (0, 0, 255), 2)
        cv2.circle(img, (int(b["cx"]), int(b["cy"])), 6, (0, 0, 255), -1)
    if a["detected"]:
        cv2.circle(img, (int(a["cx"]), int(a["cy"])), 10, (0, 200, 0), 2)
    y = 22
    for text, colour in ((label, (255, 255, 255)),
                         (f"AprilTag: {_describe(a)}", (0, 200, 0)),
                         (f"centroid: {_describe(b)}", (0, 0, 255))):
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        cv2.rectangle(img, (4, y - th - 5), (12 + tw, y + 5), (0, 0, 0), -1)
        cv2.putText(img, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 1, cv2.LINE_AA)
        y += 22
    return img


def _describe(r):
    if not r["detected"]:
        return f"nothing ({r['ms']:.0f} ms)"
    ident = f"ID {r['tag_id']} " if r.get("tag_id") is not None else ""
    return f"{ident}{r['dist']:.2f} m {r['deg']:+.1f} deg ({r['ms']:.0f} ms)"


# --- main ----------------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--source", choices=sorted(TOPICS), help="ROS camera: front (D415) or rear (C270)")
    ap.add_argument("--topic", help="ROS image topic (instead of --source)")
    ap.add_argument("--camera", help="OpenCV camera index or video file (no ROS)")
    ap.add_argument("--fovy", type=float, help="vertical field of view [deg] when there is no calibration")
    ap.add_argument("--frames", type=int, default=60, help="frames per station (default 60)")
    ap.add_argument("--tag-size", type=float, default=0.21, help="black square side [m] (default 0.21)")
    ap.add_argument("--decimate", type=float, default=2.0, help="AprilTag quad_decimate (2.0 as on the robot)")
    ap.add_argument("--show", action="store_true", help="live window while measuring (needs a display)")
    ap.add_argument("--out", default=str(Path.home() / "detection"), help="folder for the results")
    args, _ = ap.parse_known_args(argv)                      # ignores --ros-args from ros2 run

    if args.camera is not None:
        src = CvSource(args.camera, args.fovy or 42.0)
    else:
        image, info, fovy = TOPICS[args.source or "front"]
        if args.topic:
            image, info = args.topic, args.topic.rsplit("/", 1)[0] + "/camera_info"
        src = RosSource(image, info, args.fovy or fovy)
    comp = Comparer(src.intrinsics, tag_size=args.tag_size, decimate=args.decimate)

    folder = Path(args.out).expanduser() / f"compare_{datetime.now():%Y%m%d_%H%M%S}"
    folder.mkdir(parents=True, exist_ok=True)
    print(__doc__.split("At the prompt")[1].split("For every station")[0].split(":", 1)[1])
    print(f"Camera: {src.name}, fx = {src.intrinsics.fx:.1f} px.  Saving to {folder}\n")

    rows, station = [], 0
    fh = open(folder / "frames.csv", "w", newline="")
    w = csv.DictWriter(fh, fieldnames=FRAME_FIELDS, extrasaction="ignore")
    w.writeheader()
    try:
        while True:
            try:
                line = input("station> ").strip()
            except EOFError:
                break
            if line.lower() in ("q", "quit", "exit", "salir"):
                break
            if line.lower() == "r":
                print(station_table(summarise(rows)) if rows else "  nothing measured yet")
                continue
            st = parse_station(line)
            if st is None:
                print("  e.g.  1.5   |  2 0.4   |  1 0 tilted 45   |  nothing   |  r   |  q")
                continue
            x, y, note = st
            td, tdeg = truth(x, y)
            station += 1
            label = f"station {station}: " + ("no tag" if td is None else f"{td:.2f} m {tdeg:+.1f} deg") + \
                    (f" ({note})" if note else "")
            print(f"  measuring {args.frames} frames, keep still...", end="", flush=True)
            snap = None
            if hasattr(src, "flush"):
                src.flush()
            for k in range(args.frames):
                gray = src.next()
                if gray is None:
                    print("  ! no more frames")
                    break
                a, b = comp.run(gray)
                for r in (a, b):
                    rows.append(dict(time=datetime.now().strftime("%H:%M:%S.%f")[:-3], station=station,
                                     true_x=x, true_y=y, true_dist=None if td is None else round(td, 3),
                                     true_deg=None if tdeg is None else round(tdeg, 2), note=note, frame=k,
                                     method=r["method"], detected=r["detected"], tag_id=r.get("tag_id"),
                                     candidates=r["candidates"],
                                     dist=None if r.get("dist") is None else round(r["dist"], 4),
                                     deg=None if r.get("deg") is None else round(r["deg"], 2),
                                     cx=None if r.get("cx") is None else round(r["cx"], 1),
                                     cy=None if r.get("cy") is None else round(r["cy"], 1),
                                     ms=round(r["ms"], 2)))
                    w.writerow(rows[-1])
                if k == args.frames // 2 or args.show:
                    snap = annotate(gray, a, b, label)
                    if args.show:
                        cv2.imshow("compare_detectors", snap)
                        cv2.waitKey(1)
                    if k == args.frames // 2:
                        cv2.imwrite(str(folder / f"st{station:02d}.jpg"), snap)
            fh.flush()
            print("\r" + station_table([s for s in summarise(rows) if s["station"] == station]))
    except KeyboardInterrupt:
        print()
    finally:
        fh.close()
        src.close()
        if args.show:
            cv2.destroyAllWindows()
        if rows:
            summary = summarise(rows)
            with open(folder / "summary.csv", "w", newline="") as f:
                sw = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
                sw.writeheader()
                sw.writerows(summary)
            text = (f"Camera: {src.name}, fx = {src.intrinsics.fx:.1f} px, tag {args.tag_size} m, "
                    f"AprilTag decimate {args.decimate}\n\nPER STATION\n{station_table(summary)}\n\n"
                    f"OVERALL (weighted by frames)\n{overall(summary)}\n")
            (folder / "summary.txt").write_text(text)
            print("\n" + text)
        print(f"Data: {folder}")


if __name__ == "__main__":
    main()
