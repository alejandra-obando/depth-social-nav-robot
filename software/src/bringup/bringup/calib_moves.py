"""Moves the robot by typed distances and angles and logs odometry against the tape.

    ros2 run bringup calib_moves --ros-args --params-file $P -r __node:=social_nav_node

At the prompt:

    50        drive 50 cm forward            -50      50 cm backwards
    g 90      turn 90 deg left (also 90g)    g -90    90 deg right
    50 90     drive 50 cm, then turn 90 deg
    r         summary so far                 q        summary and exit (also Ctrl+D)

The robot stops when ``odometry/filtered`` says the move is done (slowly, at most
0.10 m/s and 0.5 rad/s, through the LiDAR brake like every cmd_vel).  Then it asks
what the tape says: type the number, Enter to take the LiDAR estimate, or '-' to skip.
Every move is appended to ~/calib/calib_<date>.csv, and the summary turns the
measurements into new wallens_driver.yaml values (see calib.py).

Put the robot facing a wall 1-5 m away for the straight moves (the LiDAR estimate
uses the range straight ahead), with nobody in front of it.  Ctrl+C stops it at once.
"""

import csv
import math
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from .calib import bin_scan, delta, lidar_forward, lidar_turn, parse_command, summary
from .frames import scan_points
from .social_nav_node import TOPICS, yaw_of

FIELDS = ["time", "cmd_cm", "cmd_deg", "odom_cm", "odom_side_cm", "odom_deg", "raw_cm", "raw_deg",
          "lidar_cm", "lidar_deg", "real_cm", "real_deg", "source", "brake"]


class Track:
    """Latest pose of an odometry topic, with the yaw unwrapped (a 360 deg turn counts as 360)."""

    def __init__(self):
        self.pose, self.turned, self._last = None, 0.0, None

    def update(self, msg):
        p = msg.pose.pose
        yaw = yaw_of(p.orientation)
        if self._last is not None:
            self.turned += math.degrees(wrap_deg_rad(yaw - self._last))
        self._last = yaw
        self.pose = (p.position.x, p.position.y, yaw)


def wrap_deg_rad(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class CalibMoves(Node):
    def __init__(self):
        super().__init__("calib_moves")
        for k, v in TOPICS.items():
            self.declare_parameter(f"topics.{k}", v)
        for k, v in (("x", 0.089), ("y", 0.0), ("yaw", -1.5708), ("reversed", False)):
            self.declare_parameter(f"lidar.{k}", v)
        g = self.declare_parameter
        self.raw_topic = g("raw_odom_topic", "odom").value
        self.v_max = g("calib_v_max", 0.10).value
        self.w_max = g("calib_w_max", 0.5).value
        # Current values of wallens_driver.yaml (wallens repository), for the suggestions.
        self.wheel = dict(wheel_radius=g("wheel_radius", 0.0360).value,
                          wheel_separation=g("wheel_separation", 0.2647).value,
                          k_left=g("k_left", 1.000).value)
        T = {k: self.get_parameter(f"topics.{k}").value for k in TOPICS}
        self.odom, self.raw = Track(), Track()
        self.scan, self.scan_time, self.brake = None, 0.0, False
        self.create_subscription(Odometry, T["odom"], self.odom.update, 10)
        self.create_subscription(Odometry, self.raw_topic, self.raw.update, 10)
        self.create_subscription(LaserScan, T["scan"], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, "freno_obstaculo", self.on_brake, 10)
        self.pub = self.create_publisher(Twist, T["cmd_vel"], 10)

    def on_scan(self, msg):
        p = lambda k: self.get_parameter(f"lidar.{k}").value  # noqa: E731
        a, r = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                           p("x"), p("y"), p("yaw"), p("reversed"))
        self.scan, self.scan_time = bin_scan(a, r), time.monotonic()

    def on_brake(self, msg):
        self.brake = self.brake or msg.data

    # --- motion ------------------------------------------------------------------------
    def send(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def stop(self):
        for _ in range(5):
            self.send()
            time.sleep(0.02)

    def _run(self, progress, target, command, slowest):
        """Publish ``command(remaining)`` = (v, omega) every 50 ms until ``progress()`` reaches
        ``target``.  Returns a note if it stopped for another reason."""
        t0 = best_t = time.monotonic()
        best = progress()
        expected = target / slowest
        while True:
            done = progress()
            remaining = target - done
            if remaining <= target * 0.005 + 1e-3:
                return ""
            now = time.monotonic()
            if done > best + 0.01 * target + 1e-3:
                best, best_t = done, now
            if now - best_t > 2.5:
                return "no progress for 2.5 s (LiDAR brake?)"
            if now - t0 > 3 * expected + 5:
                return "timeout"
            self.send(*command(remaining))
            time.sleep(0.05)

    def drive(self, cm):
        sign, target = math.copysign(1.0, cm), abs(cm) / 100.0
        x0, y0, th0 = self.odom.pose
        c, s = math.cos(th0), math.sin(th0)

        def progress():
            x, y, _ = self.odom.pose
            return sign * (c * (x - x0) + s * (y - y0))

        return self._run(progress, target,
                         lambda rem: (sign * float(np.clip(0.6 * rem + 0.02, 0.04, self.v_max)), 0.0), 0.04)

    def turn(self, deg):
        sign, target = math.copysign(1.0, deg), math.radians(abs(deg))
        start = self.odom.turned
        return self._run(lambda: sign * math.radians(self.odom.turned - start), target,
                         lambda rem: (0.0, sign * float(np.clip(1.2 * rem + 0.1, 0.15, self.w_max))), 0.15)

    # --- one command -----------------------------------------------------------------------
    def wait_scan(self, after):
        t = time.monotonic()
        while self.scan_time <= after and time.monotonic() - t < 1.0:
            time.sleep(0.02)
        return None if self.scan_time <= after else self.scan.copy()

    def execute(self, cm, deg):
        if self.odom.pose is None or self.raw.pose is None:
            print("  no odometry yet (odometry/filtered and /odom): is the wallens service running?")
            return None
        scan0 = self.wait_scan(time.monotonic() - 0.5)
        o0, r0 = self.odom.pose, self.raw.pose
        ot0, rt0 = self.odom.turned, self.raw.turned
        self.brake = False
        notes = []
        try:
            if cm:
                notes.append(self.drive(cm))
                self.stop()
                time.sleep(0.5)
            if deg:
                notes.append(self.turn(deg))
        finally:
            self.stop()
        time.sleep(1.0)                                   # let the robot and the EKF settle
        scan1 = self.wait_scan(time.monotonic())
        f_cm, side_cm, f_deg = delta(o0, self.odom.pose, self.odom.turned - ot0)
        r_cm, _, r_deg = delta(r0, self.raw.pose, self.raw.turned - rt0)
        l_cm = l_deg = None
        if scan0 is not None and scan1 is not None:
            if cm and not deg:
                l_cm = lidar_forward(scan0, scan1)
            if deg and not cm:
                l_deg = lidar_turn(scan0, scan1, f_deg)
        row = dict(time=datetime.now().strftime("%H:%M:%S"), cmd_cm=cm, cmd_deg=deg,
                   odom_cm=round(f_cm, 1), odom_side_cm=round(side_cm, 1), odom_deg=round(f_deg, 1),
                   raw_cm=round(r_cm, 1), raw_deg=round(r_deg, 1),
                   lidar_cm=None if l_cm is None else round(l_cm, 1),
                   lidar_deg=None if l_deg is None else round(l_deg, 1),
                   real_cm=None, real_deg=None, source="", brake=self.brake)
        note = "; ".join(n for n in notes if n)
        print(f"  odometry: {f_cm:+.1f} cm forward, {side_cm:+.1f} cm to the left, {f_deg:+.1f} deg"
              f"   (wheels alone: {r_cm:+.1f} cm, {r_deg:+.1f} deg)" + (f"   ! {note}" if note else "")
              + ("   ! the LiDAR brake acted" if self.brake else ""))
        return row


def ask(prompt, estimate):
    """Tape value typed by the user; Enter = ``estimate``; '-' = None."""
    hint = f"Enter = LiDAR {estimate:+.1f}" if estimate is not None else "Enter = skip"
    while True:
        t = input(f"  {prompt} ({hint}, '-' = skip): ").strip().replace(",", ".")
        if t == "-" or (not t and estimate is None):
            return None, ""
        if not t:
            return estimate, "lidar"
        try:
            return float(t), "tape"
        except ValueError:
            print("  type a number, Enter or '-'")


def main():
    rclpy.init()
    node = CalibMoves()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    folder = Path.home() / "calib"
    folder.mkdir(exist_ok=True)
    path = folder / f"calib_{datetime.now():%Y%m%d_%H%M}.csv"
    rows = []
    print(__doc__.split("At the prompt:")[1].split("The robot stops")[0])
    print(f"Saving to {path}\n")
    try:
        with open(path, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=FIELDS)
            w.writeheader()
            while True:
                try:
                    line = input("move> ").strip().lower()
                except EOFError:
                    break
                if line in ("q", "quit", "exit", "salir"):
                    break
                if line == "r":
                    print(summary(rows, **node.wheel))
                    continue
                cmd = parse_command(line)
                if cmd is None:
                    print("  e.g. 50   g 90   50 90   r   q")
                    continue
                cm, deg = cmd
                if abs(cm) > 300 or abs(deg) > 720:
                    print("  at most 300 cm and 720 deg per move")
                    continue
                row = node.execute(cm, deg)
                if row is None:
                    continue
                src = []
                if cm:
                    row["real_cm"], s = ask("tape, distance driven [cm]", row["lidar_cm"])
                    src.append(s)
                if deg:
                    row["real_deg"], s = ask("real turn [deg, + = left]", row["lidar_deg"])
                    src.append(s)
                row["source"] = "+".join(x for x in src if x)
                rows.append(row)
                w.writerow(row)
                fh.flush()
    except KeyboardInterrupt:
        print()
    finally:
        node.stop()
        print("\n" + summary(rows, **node.wheel))
        print(f"\nData: {path}")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
