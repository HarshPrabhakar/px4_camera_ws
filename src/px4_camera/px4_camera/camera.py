"""Shared Gazebo camera reception and lossless ROS image conversion."""
from collections import deque
from threading import Condition

from gz.msgs10.image_pb2 import Image as GzImage
from gz.transport13 import Node
from sensor_msgs.msg import Image

from .topics import discover


class Camera:
    def __init__(self, topic=None):
        self.topic = topic or discover()
        self.frames = deque(maxlen=1)
        self.ready = Condition()
        self.transport = Node()
        if not self.transport.subscribe(GzImage, self.topic, self.receive):
            raise RuntimeError(f'Gazebo subscription failed: {self.topic}')

    def receive(self, frame):
        # Never block the Gazebo callback on a slow display or inference.
        with self.ready:
            self.frames.append(frame)
            self.ready.notify()

    def read(self, timeout=.03):
        with self.ready:
            if self.ready.wait_for(lambda: bool(self.frames), timeout):
                return self.frames.pop()
        return None

    def close(self):
        self.transport.unsubscribe(self.topic)


def camera_message(raw, pixels, include_data=True):
    formats = raw.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
    name = formats.values_by_number[raw.pixel_format_type].name
    encoding = {'RGB_INT8': 'rgb8', 'BGR_INT8': 'bgr8'}[name]
    msg = Image(width=raw.width, height=raw.height, step=raw.step, encoding=encoding)
    msg.header.frame_id = 'x500_front_optical'
    msg.header.stamp.sec = raw.header.stamp.sec
    msg.header.stamp.nanosec = raw.header.stamp.nsec
    if include_data:
        msg.data.frombytes(pixels)
    return msg
