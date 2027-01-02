"""Match measured tracks to the RGB exposure used by the registration node."""
import argparse
from collections import OrderedDict
import os
from pathlib import Path
import signal
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from px4_camera_interfaces.msg import CameraBoxArray, CameraObjectArray

from .camera_geometry import load_rig
from .object_localization import localize
from .registration_node import FRAMES, OUTPUT, TOPICS, stamp

WINDOW = 'X500 | Camera XYZ in metres | Q to exit'
OBJECTS = '/localization/objects/camera'
VIEW = '/localization/image'


class ExactFrames:
    """Bounded join in capture time. A join consumes the frame, never reuses it."""
    def __init__(self, names, capacity=8, frames=None):
        self.frames = frames or {key: FRAMES['rgb'] for key in names}
        self.names = names
        self.capacity = capacity
        self.queues = {name: OrderedDict() for name in names}
        self.latest = {}
        self.consumed = -1

    def add(self, name, msg):
        t = stamp(msg)
        if msg.header.frame_id != self.frames[name]:
            raise ValueError(f'{name} must use frame {self.frames[name]}')
        if t < self.latest.get(name, t):
            for queue in self.queues.values():
                queue.clear()
            self.latest.clear()
            self.consumed = -1
        self.latest[name] = t
        if t <= self.consumed:
            return None
        queue = self.queues[name]
        queue[t] = msg
        if len(queue) > self.capacity:
            queue.popitem(last=False)
        if not all(t in q for q in self.queues.values()):
            return None
        result = tuple(self.queues[k][t] for k in self.names)
        self.consumed = t
        for q in self.queues.values():
            while q and next(iter(q)) <= t:
                q.popitem(last=False)
        return result


def draw(rgb, measurements):
    if (rgb.encoding not in ('rgb8', 'bgr8') or rgb.step < 3*rgb.width
            or len(rgb.data) != rgb.step*rgb.height):
        raise ValueError('Expected a valid RGB or BGR image')
    pixels = np.ndarray((rgb.height, rgb.width, 3), np.uint8,
                        buffer=rgb.data, strides=(rgb.step, 3, 1))
    image = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if rgb.encoding == 'rgb8' else pixels.copy()
    font = cv2.FONT_HERSHEY_SIMPLEX
    taken = []
    for item in measurements.objects:
        b = item.box
        color = (102, 235, 124) if item.valid else (32, 173, 250)
        cv2.rectangle(image, (b.left, b.top), (b.right-1, b.bottom-1), color, 2)
        cv2.drawMarker(image, (round(item.u), round(item.v)), color, cv2.MARKER_CROSS, 16, 2)
        title = f'#{b.track_id} {b.label}  {b.confidence:.0%}'
        p = item.position
        lines = ([title + f'   R {item.range_m:.2f} m',
                  f'X {p.x:+.2f}   Y {p.y:+.2f}   Z {p.z:.2f}'] if item.valid
                 else [title + '   No depth'])
        width = max(cv2.getTextSize(s, font, .58, 1)[0][0] for s in lines)+20
        height = 24*len(lines)+10
        x = max(0, min(b.left, rgb.width-width))
        choices = [b.top-height-3, b.bottom+3, *range(50, rgb.height-height, height+3)]
        y = next((y for y in choices if 45 <= y <= rgb.height-height and
                  all(x+width <= a or x >= c or y+height <= d or y >= e
                      for a, d, c, e in taken)), 48)
        taken.append((x, y, x+width, y+height))
        cv2.rectangle(image, (x, y), (x+width, y+height), (25, 22, 19), -1)
        for i, line in enumerate(lines):
            cv2.putText(image, line, (x+10, y+23+24*i), font, .58,
                        color if not i else (255, 255, 255), 1, cv2.LINE_AA)
    valid = sum(obj.valid for obj in measurements.objects)
    status = f'{valid}/{len(measurements.objects)} valid' if measurements.enabled else 'AI OFF'
    cv2.rectangle(image, (0, 0), (rgb.width, 42), (28, 23, 18), -1)
    cv2.putText(image, f'Camera XYZ (m)   |   R = range   |   {status}', (14, 29),
                font, .78, (255, 255, 255), 2, cv2.LINE_AA)
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true', help='Publish without an OpenCV window')
    parser.add_argument('--px4', default=os.environ.get('PX4_DIR', Path.home()/'src/PX4-Autopilot'))
    parser.add_argument('--rig', default=Path.home()/'px4_camera_ws/models/x500_mono_cam_d435/model.sdf')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    cameras = load_rig(args.px4, args.rig)
    depth = cameras['depth']
    shift = depth.transform_to(cameras['rgb'])[2, 3]
    limits = depth.near + shift, depth.far + shift
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('x500_object_localization')
    qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
    objects = node.create_publisher(CameraObjectArray, OBJECTS, qos)
    view = node.create_publisher(Image, VIEW, qos)
    measurements = ExactFrames(('tracks', 'depth', 'info'))
    images = ExactFrames(('rgb', 'objects'))
    opened = stopping = False
    last = time.monotonic()
    count = 0

    def stop(*_):
        nonlocal stopping
        stopping = True

    def render(name, msg):
        nonlocal opened
        if args.headless and not view.get_subscription_count():
            return
        pair = images.add(name, msg)
        if not pair:
            return
        frame = draw(*pair)
        if view.get_subscription_count():
            output = Image(header=msg.header, width=frame.shape[1], height=frame.shape[0],
                           encoding='bgr8', step=frame.shape[1]*3)
            output.data.frombytes(memoryview(frame).cast('B'))
            view.publish(output)
        if not args.headless:
            if not opened:
                cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
                cv2.resizeWindow(WINDOW, 960, 720)
                opened = True
            cv2.imshow(WINDOW, frame)

    def receive(key, msg):
        nonlocal last, count
        try:
            if key == 'rgb':
                render(key, msg)
                return
            pair = measurements.add(key, msg)
            if pair:
                output = localize(*pair, limits)
                objects.publish(output)
                last = time.monotonic()
                count += 1
                if count == 1 or count % 100 == 0:
                    node.get_logger().info(f'{OBJECTS} frames={count} tracks={len(output.objects)}')
                render('objects', output)
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=3.)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        for key, topic, kind in [('tracks', '/perception/tracks', CameraBoxArray),
                                 ('depth', OUTPUT, Image), ('info', '/camera/rgb/camera_info', CameraInfo)]:
            node.create_subscription(kind, topic, lambda msg, k=key: receive(k, msg), qos)
        # Headless XYZ requires only boxes, registered Z and CameraInfo.
        # Avoid deserializing full RGB frames until an overlay consumer appears.
        rgb_sub = None

        def update_preview():
            nonlocal rgb_sub, images
            needed = not args.headless or view.get_subscription_count() > 0
            if needed and rgb_sub is None:
                rgb_sub = node.create_subscription(Image, TOPICS['rgb'], lambda m: receive('rgb', m), qos)
            elif not needed and rgb_sub is not None:
                node.destroy_subscription(rgb_sub)
                rgb_sub = None
                images = ExactFrames(('rgb', 'objects'))

        update_preview()
        if args.headless:
            node.create_timer(.25, update_preview)
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if opened and (cv2.waitKey(1) & 255 in (27, ord('q')) or
                           cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1):
                break
            if time.monotonic()-last > 4:
                node.get_logger().warning(f'Waiting for exact RGB stamps. Check --track and registration. '
                                          f'Last stamps (ns): {measurements.latest}')
                if opened:
                    cv2.destroyWindow(WINDOW)
                    opened = False
                last = time.monotonic()
    finally:
        if opened:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
