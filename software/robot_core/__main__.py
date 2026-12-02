"""Starts robot_core.

On the Pi:  python3 -m robot_core [--dry-run]          (with ROS sourced; robot-core.service does it)
On the PC:  python -m robot_core --no-ros              (simulated odometry, no ROS)
"""
import argparse
import logging
import signal
import sys
from dataclasses import replace

from .app import Robot
from .cameras import SOCKET_PATH, StreamerClient
from .protocol import CONTROL_PORT
from .server import ControlServer
from .voice import Voice


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--port", type=int, default=CONTROL_PORT)
    ap.add_argument("--no-ros", action="store_true", help="simulated odometry (test on the PC)")
    ap.add_argument("--dry-run", action="store_true", help="publishes on cmd_vel_dry: the wheels do not move")
    ap.add_argument("--camera-socket", default=SOCKET_PATH, help='cam_streamer socket ("" = do not use)')
    ap.add_argument("--log", metavar="FILE", help="saves one STATE per tick (jsonl)")
    ap.add_argument("--record-cloud", metavar="FOLDER",
                    help="saves depth + pose + LiDAR in FOLDER/cloud_<date> (pc/cloud_video.py)")
    a, rest = ap.parse_known_args()
    if rest and rest[0] != "--ros-args":
        ap.error(f"unknown arguments: {rest}")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s", stream=sys.stdout)

    cameras = StreamerClient(a.camera_socket) if a.camera_socket and not a.no_ros else None
    cloud = None
    if a.record_cloud and cameras is not None:
        from .cloud_recorder import CloudRecorder
        cloud = CloudRecorder(a.record_cloud)
    robot = Robot(ControlServer(a.port), Voice(), cameras, log_path=a.log, cloud=cloud)
    nav = robot.engine.navigation
    if hasattr(nav, "g") and hasattr(nav.g, "plan_in_thread"):   # the return plan does not slow the tick
        nav.g = replace(nav.g, plan_in_thread=True)
    logging.getLogger("robot_core").info("control listening on TCP %d", robot.server.port)
    try:
        if a.no_ros:
            from .sim_adapter import SimLoop
            loop = SimLoop(robot)
            signal.signal(signal.SIGTERM, lambda *_: loop.stop())
            try:
                loop.run()
            except KeyboardInterrupt:
                pass
        else:
            from .ros_adapter import run
            run(robot, a.dry_run)
    finally:
        robot.close()


if __name__ == "__main__":
    main()
