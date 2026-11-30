"""AprilTag task. A packet describes one source frame, including a negative detection."""
import json
from dataclasses import asdict

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from navigation.controllers import FollowController
from navigation.interlock import fresh
from navigation.state_machine import State
from perception.apriltag_detector import combine
from .social_nav_node import SensorTask, stamp, image_to_gray


class TrackingNode(SensorTask):
    def __init__(self):
        super().__init__("tracking")
        self.follow = FollowController(self.params.follow_distance, v_max=self.params.v_follow)
        self.pub = self.create_publisher(String, "/social_nav/tracking", 1)
        self.latest = {}
        self.phase = 1
        if self.mode == "exam":
            self.create_subscription(String, "/social_nav/state", self.on_state, 1)
        for cam in ("front", "rear"):
            if self.mode in ("navigation", "follow") and cam == "rear":
                continue
            if self.mode == "guide" and cam == "front":
                continue
            self.create_subscription(CameraInfo, self.topics[cam+"_info"],
                                     lambda msg, c=cam: self.on_info(c, msg), qos_profile_sensor_data)
            self.create_subscription(Image, self.topics[cam+"_image"],
                                     lambda msg, c=cam: self.image(c, msg), qos_profile_sensor_data)
            self.latest[cam] = 0.
        self.create_timer(0.1, self.heartbeat)

    def on_state(self, msg):
        self.phase = State(msg.data).phase

    def heartbeat(self):
        for camera, timestamp in self.latest.items():
            if camera == "rear" and self.mode == "exam" and self.phase == 1:
                continue
            if not fresh(self.now(), timestamp, .25):
                self.publish(camera, timestamp, "stale", [], None, 0., 0.)

    def publish(self, camera, timestamp, status, tags, distance, v, omega):
        self.pub.publish(String(data=json.dumps(dict(camera=camera, stamp=timestamp, status=status,
            tags=[asdict(t) for t in tags], distance=distance, v=v, omega=omega))))

    def image(self, cam, msg):
        rate = "camera_rate"
        if self.mode == "exam":
            if cam == "rear" and self.phase == 1:
                return
            if cam == "front" and self.phase == 2:
                rate = "corner_rate"
        if cam not in self.detectors or not self._due(cam, rate):
            return
        ts = stamp(msg)
        if not fresh(self.now(), ts, .25):
            return
        tags = self.detectors[cam].detect(image_to_gray(msg))
        ids = self.params.back_tag_ids if cam == "front" else self.params.chest_tag_ids
        target = combine(tags, ids)          # mean of the person's tags in view (both calves, both chest tags)
        dt = ts - self.latest[cam]
        self.latest[cam] = ts
        v = omega = 0.
        if cam == "front":
            if target is None or dt >= .25:
                self.follow.reset()
            if target is not None:
                v, angle = self.follow(target.distance, target.bearing, dt)
                omega = self.params.k_omega * angle
        self.publish(cam, ts, "valid" if target else "lost", tags,
                     target.distance if target else None, v, omega)


def main():
    rclpy.init()
    node = TrackingNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
