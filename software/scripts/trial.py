"""Bounded operator trial on the Pi. The operator grants a short lease via a stamped intent."""
import json
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

# freno_lidar, /freno_obstaculo and /parada belong to the Wallens base robot (another repository): their
# names are kept as they are there.
TOPICS = ["/scan", "/odometry/filtered", "/social_nav/decision", "/social_nav/enable",
          "/cmd_vel", "/cmd_vel_safe", "/freno_obstaculo", "/parada", "/social_nav/state",
          "/social_nav/alert", "/social_nav/event", "/social_nav/tracking"]


def interrupt(*_):
    raise KeyboardInterrupt


def main():
    mode, kind, run_id, commit = sys.argv[1:]
    folder = Path.home() / "social_nav_trials" / run_id
    folder.mkdir(parents=True)
    os.chdir(folder)
    meta = dict(commit=commit, mode=mode, case=run_id, kind=kind, result="pending",
                decision="review the bag", video=None, place="", setup="")
    report = Path("trial.json")
    report.write_text(json.dumps(meta, indent=2))
    meta["place"] = input("Place: ")
    meta["setup"] = input("Setup, measured distances, person in charge of the kill switch: ")
    report.write_text(json.dumps(meta, indent=2))
    dry = kind == "dry"
    cmd = "/cmd_vel_dry" if dry else "/cmd_vel"
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("trial_operator")
    enable = node.create_publisher(TwistStamped, "/social_nav/enable", 1)
    event = node.create_publisher(String, "/social_nav/event", 10)
    decision = {}

    def received(msg):
        decision.update(json.loads(msg.data))

    node.create_subscription(String, "/social_nav/decision", received, 1)
    procs = []
    def start(name, *args):
        with open(name + ".log", "w") as log:
            proc = sp.Popen(["ros2", *args], stdin=sp.DEVNULL, stdout=log, stderr=sp.STDOUT,
                            start_new_session=True)
        procs.append(proc)
        return proc

    def mark(label):
        t = node.get_clock().now().nanoseconds
        with open("events.jsonl", "a") as log:
            print(json.dumps([t, label]), file=log)
        event.publish(String(data=label))

    def graph():
        # Match the complete pre-brake and post-brake chain before renewing the lease.
        publishers = node.get_publishers_info_by_topic
        subscribers = node.get_subscriptions_info_by_topic
        def names(infos):
            return sorted(x.node_name for x in infos)
        return (names(publishers(cmd)) == ["social_nav_node"] and
                names(publishers("/cmd_vel_safe")) == ["freno_lidar"] and
                ("wallens_driver" in names(subscribers("/cmd_vel_safe"))) and
                ("freno_lidar" in names(subscribers("/cmd_vel"))) and
                "wallens_driver" not in names(subscribers("/cmd_vel")) and
                (not dry or (not publishers("/cmd_vel") and
                             names(subscribers(cmd)) == ["rosbag2_recorder"])) and
                names(publishers("/social_nav/enable")) == ["trial_operator"] and
                all("rosbag2_recorder" in names(subscribers(topic))
                    for topic in (cmd, "/cmd_vel_safe", "/social_nav/decision", "/odometry/filtered")))

    def healthy():
        if any(p.poll() is not None for p in procs):
            raise RuntimeError("The launch or the capture ended")
        if not graph():
            raise RuntimeError("Command chain or capture incomplete")
        age = node.get_clock().now().nanoseconds * 1e-9 - decision.get("t", 0)
        if not 0 <= age < .25:
            raise RuntimeError("Navigation decision expired")

    try:
        signal.signal(signal.SIGHUP, interrupt)
        signal.signal(signal.SIGTERM, interrupt)
        if sp.run(["systemctl", "is-active", "--quiet", "social-nav"]).returncode == 0:
            raise RuntimeError("Stop the social-nav service before this trial")
        start("launch", "launch", "bringup", "social_nav.launch.py", "mode:="+mode,
              "dry_run:="+str(dry).lower())
        topics = TOPICS + (["/cmd_vel_dry"] if dry else [])
        start("capture", "bag", "record", "-s", "mcap", "-o", "bag", *topics)
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline and not (decision and graph()):
            if any(p.poll() is not None for p in procs):
                raise RuntimeError("Check launch.log and capture.log")
            rclpy.spin_once(node, timeout_sec=.15)
        healthy()
        for name in ["social_nav_node", "freno_lidar", "wallens_driver"] + ([] if mode=="navigation" else ["tracking"]):
            with open(name+".yaml", "w") as target:
                sp.run(["ros2", "param", "dump", "/"+name], stdout=target, check=True, timeout=12)
        print("Enter enables up to 20 s (theoretical maximum 1 m). Ctrl+C aborts.")
        input("With the track and the stop ready, Enter: ")
        mark("order_start")
        end = time.monotonic() + 20
        next_display = 0.
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            healthy()
            if time.monotonic() >= next_display:
                print(f"{decision['reason']}  intent={decision['intent']}  cmd={decision['cmd']}  "
                      f"LiDAR={decision['scan_m']:.2f} m  depth={decision['depth_m']:.2f} m", flush=True)
                next_display = time.monotonic() + .5
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.twist.linear.x = .05
            enable.publish(msg)
            time.sleep(.04)
        mark("order_end")
        print("Order expired. Check that it stopped.")
    except BaseException as exc:
        mark("aborted "+type(exc).__name__+" "+str(exc))
        meta.update(result="aborted", decision="review the cause before repeating")
        raise
    finally:
        enable.publish(TwistStamped())
        time.sleep(1)  # record brake and odometry after lease expiry
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=12)
                except sp.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGTERM)
                    p.wait(timeout=5)
        report.write_text(json.dumps(meta, ensure_ascii=False, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
