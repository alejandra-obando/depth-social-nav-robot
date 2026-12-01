"""Adaptador ROS mínimo (docs/arquitectura_v2.md §3): odometry/filtered y scan entran, cmd_vel sale.

    cmd_vel -> freno_lidar -> cmd_vel_safe -> wallens_driver

Con --dry-run publica en cmd_vel_dry: las ruedas no se mueven nunca.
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

from .app import PERIODO, Robot
from .core.navegacion import Barrido


def sello_monotonico(header_ns: int, ahora_ros_ns: int, ahora_mono_ns: int) -> int:
    """Pasa el sello ROS (reloj del sistema) a CLOCK_MONOTONIC restando la antigüedad del mensaje."""
    edad = ahora_ros_ns - header_ns
    return ahora_mono_ns - (edad if 0 <= edad <= 500_000_000 else 0)


class NodoRobot(Node):
    def __init__(self, robot: Robot, topico_cmd: str):
        super().__init__("robot_core")
        self.robot = robot
        self.topico_cmd = topico_cmd
        self.pub = self.create_publisher(Twist, topico_cmd, 1)
        self.create_subscription(Odometry, "odometry/filtered", self.on_odom, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        reloj = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(PERIODO, self.tick, clock=reloj)
        self.create_timer(5.0, self.revisar, clock=reloj)
        self.get_logger().info(f"robot_core publicando en {topico_cmd}")

    def _sello(self, msg) -> int:
        s = msg.header.stamp
        return sello_monotonico(s.sec * 1_000_000_000 + s.nanosec, self.get_clock().now().nanoseconds,
                                time.monotonic_ns())

    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            self.robot.odom(self._sello(msg), p.x, p.y, yaw)

    def on_scan(self, msg: LaserScan):
        self.robot.nucleo.recibir_scan(Barrido(self._sello(msg), msg.angle_min, msg.angle_increment,
                                               msg.range_min, msg.range_max, msg.ranges))

    def publicar(self, v: float, w: float):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def tick(self):
        self.publicar(*self.robot.paso(time.monotonic_ns()))

    def revisar(self):
        if self.count_publishers(self.topico_cmd) > 1:
            self.get_logger().error(f"hay OTRO publicador en {self.topico_cmd} (¿social-nav v1 o mision "
                                    "activos?): detenlo")


def correr(robot: Robot, dry_run: bool = False) -> None:
    # Sin los manejadores de rclpy, Ctrl+C / SIGINT llega como KeyboardInterrupt con el contexto
    # vivo y se alcanza a publicar el cero final.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = NodoRobot(robot, "cmd_vel_dry" if dry_run else "cmd_vel")
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            nodo.publicar(0.0, 0.0)
            time.sleep(0.2)
        except Exception:
            pass
        nodo.destroy_node()
        rclpy.try_shutdown()
