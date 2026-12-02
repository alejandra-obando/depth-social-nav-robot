"""Minimal ROS adapter (docs/architecture_v2.md §3): odometry/filtered and scan come in, cmd_vel goes out.

    cmd_vel -> lidar_brake -> cmd_vel_safe -> wallens_driver

With --dry-run it publishes on cmd_vel_dry: the wheels never move.
"""
from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from .app import PERIOD, Robot
from .core.navigation import Scan


def monotonic_stamp(header_ns: int, ros_now_ns: int, mono_now_ns: int) -> int:
    """Converts the ROS stamp (system clock) to CLOCK_MONOTONIC by subtracting the message age."""
    age = ros_now_ns - header_ns
    return mono_now_ns - (age if 0 <= age <= 500_000_000 else 0)


class RobotNode(Node):
    def __init__(self, robot: Robot, cmd_topic: str):
        super().__init__("robot_core")
        self.robot = robot
        self.cmd_topic = cmd_topic
        self.pub = self.create_publisher(Twist, cmd_topic, 1)
        self.create_subscription(Odometry, "odometry/filtered", self.on_odom, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(PERIOD, self.tick, clock=clock)
        self.create_timer(5.0, self.check, clock=clock)
        self.get_logger().info(f"robot_core publishing on {cmd_topic}")

    def _stamp(self, msg) -> int:
        s = msg.header.stamp
        return monotonic_stamp(s.sec * 1_000_000_000 + s.nanosec, self.get_clock().now().nanoseconds,
                               time.monotonic_ns())

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            self.robot.odom(self._stamp(msg), p.x, p.y, yaw)

    def on_scan(self, msg: LaserScan):
        self.robot.engine.receive_scan(Scan(self._stamp(msg), msg.angle_min, msg.angle_increment,
                                            msg.range_min, msg.range_max, msg.ranges))

    def publish(self, v: float, w: float):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def tick(self):
        self.publish(*self.robot.step(time.monotonic_ns()))

    def check(self):
        if self.count_publishers(self.cmd_topic) > 1:
            self.get_logger().error(f"there is ANOTHER publisher on {self.cmd_topic} (social-nav v1 or a "
                                    "mission running?): stop it")


def run(robot: Robot, dry_run: bool = False) -> None:
    # Without the rclpy handlers, Ctrl+C / SIGINT arrives as KeyboardInterrupt with the context
    # still alive, so the final zero command can still be published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RobotNode(robot, "cmd_vel_dry" if dry_run else "cmd_vel")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publish(0.0, 0.0)
            time.sleep(0.2)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()
