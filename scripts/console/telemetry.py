"""Read-only Gazebo telemetry for one X500."""
import math
import os
import time

from gz.msgs10.actuators_pb2 import Actuators
from gz.msgs10.navsat_pb2 import NavSat
from gz.transport13 import Node


class Telemetry:
    def __init__(self):
        self.node = Node()
        self.model = os.getenv("X500_MODEL", "x500_mono_cam_0")
        self.nav = self.motors = (0, ())
        self.gps = None
        self.motor_topic = f"/{self.model}/command/motor_speed"
        if not self.node.subscribe(Actuators, self.motor_topic, self.on_motors):
            raise RuntimeError(f"Cannot subscribe to {self.motor_topic}")

    def discover(self):
        prefix = f"/model/{self.model}/"
        topics = self.node.topic_list()
        matches = [t for t in topics if prefix in t and t.endswith("/navsat")]
        gps = matches[0] if len(matches) == 1 else None
        if gps != self.gps:
            if self.gps:
                self.node.unsubscribe(self.gps)
            self.nav = (0, ())
            self.gps = gps if gps and self.node.subscribe(NavSat, gps, self.on_nav) else None

    def on_nav(self, msg):
        speed = math.hypot(msg.velocity_east, msg.velocity_north)
        self.nav = time.monotonic(), (f"{msg.altitude:.1f} m", f"{speed:.2f} m/s",
                                      f"{msg.latitude_deg:.6f}°", f"{msg.longitude_deg:.6f}°")

    def on_motors(self, msg):
        self.motors = time.monotonic(), tuple(f"{v:.0f}" for v in msg.velocity[:4])

    def readings(self):
        now = time.monotonic()
        for stamp, values in (self.nav, self.motors):
            yield values if now - stamp < 3 and len(values) == 4 else ("—",) * 4

    def close(self):
        for topic in self.node.subscribed_topics():
            self.node.unsubscribe(topic)
