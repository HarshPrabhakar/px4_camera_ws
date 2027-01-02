"""Pair native ROS images and publish depth in the X500 RGB optical frame."""
import argparse
from collections import deque
import math
import os
import signal
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from .camera_geometry import load_rig
from .depth_registration import Registration

FRAMES = {'rgb': 'x500_front_optical', 'depth': 'x500_d435_depth_optical'}
TOPICS = {'rgb': '/camera/image_raw', 'depth': '/camera/depth/image_raw'}
OUTPUT = '/camera/depth_registered/image_raw'
WINDOW = 'X500 | RGB + depth edges / registered Z | Q to close'


def camera_info(camera, header):
    info = CameraInfo(header=header, width=camera.width, height=camera.height,
                      distortion_model='plumb_bob', d=[0.]*5)
    info.k = camera.matrix.ravel()
    info.r = np.eye(3).ravel()
    # Both native streams have their own optical origin. Extrinsics are applied once.
    info.p = np.column_stack((camera.matrix, np.zeros(3))).ravel()
    return info


def pixels(msg, name, camera):
    if (msg.header.frame_id != FRAMES[name] or
            (msg.width, msg.height) != (camera.width, camera.height)):
        raise ValueError(f'{name} frame or dimensions disagree with the X500 SDF')
    if name == 'depth' and msg.encoding == '32FC1':
        dtype = '>f4' if msg.is_bigendian else '<f4'
        shape, strides, size = (msg.height, msg.width), (msg.step, 4), 4
    elif name == 'rgb' and msg.encoding in ('rgb8', 'bgr8'):
        dtype = 'u1'
        shape, strides, size = (msg.height, msg.width, 3), (msg.step, 3, 1), 3
    else:
        raise ValueError(f'Unsupported {name} encoding {msg.encoding}')
    if msg.step < size*msg.width or len(msg.data) != msg.step*msg.height:
        raise ValueError('Image stride or data size mismatch')
    return np.ndarray(shape, dtype=dtype, buffer=msg.data, strides=strides)


def stamp(msg):
    t = msg.header.stamp
    return t.sec*1_000_000_000 + t.nanosec


class Pairs:
    """Bound memory and match each simulation stamp once, tolerating mount start phase."""
    def __init__(self, tolerance_ms):
        self.limit = round(tolerance_ms*1e6)
        self.queues = {k: deque(maxlen=4) for k in TOPICS}
        self.last = {}

    def add(self, name, msg):
        t = stamp(msg)
        if t < self.last.get(name, t):  # simulator reset
            for queue in self.queues.values():
                queue.clear()
            self.last.clear()
        if self.last.get(name) == t:
            return None
        self.last[name] = t
        other = 'depth' if name == 'rgb' else 'rgb'
        q = self.queues[other]
        while q and stamp(q[0]) < t-self.limit:
            q.popleft()
        if not q or stamp(q[0]) > t+self.limit:
            self.queues[name].append(msg)
            return None
        while len(q) > 1 and abs(stamp(q[1])-t) < abs(stamp(q[0])-t):
            q.popleft()
        self.queues[name].clear()
        match = q.popleft()
        return (msg, match) if name == 'rgb' else (match, msg)


def preview(rgb, z, near, far):
    """Fill small gaps only for the diagnostic view, never in published depth."""
    data = np.nan_to_num(z, nan=0.)
    filled = np.where(data > 0, data, cv2.dilate(data, np.ones((3, 3), np.uint8)))
    scaled = np.clip((far-filled)*255/(far-near), 0, 255).astype('uint8')
    color = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
    color[filled == 0] = 0
    edges = cv2.Canny(scaled, 10, 20)
    left = rgb.copy()
    left[cv2.dilate(edges, np.ones((3, 3), np.uint8)) > 0] = (0, 255, 255)
    for panel, title in ((left, 'RGB   /   yellow = depth edges'),
                         (color, f'Registered Z   /   {near:g} to {far:g} m   /   black = no data')):
        cv2.rectangle(panel, (0, 0), (panel.shape[1], 67), (30, 27, 23), -1)
        cv2.putText(panel, title, (26, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.05,
                    (255, 255, 255), 2, cv2.LINE_AA)
    return np.hstack((left, color))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4', default=os.environ.get('PX4_DIR', Path.home()/'src/PX4-Autopilot'))
    parser.add_argument('--rig', default=Path.home()/'px4_camera_ws/models/x500_mono_cam_d435/model.sdf')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--sync-ms', type=float, default=17.)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not 0 <= args.sync_ms <= 20:
        parser.error('Use a synchronization tolerance of 0–20 ms.')
    cameras = load_rig(args.px4, args.rig)
    for name, cam in cameras.items():
        print(f'{name}: {cam.width}x{cam.height} f={cam.focal:.3f} px '
              f'FOV={math.degrees(cam.hfov):.3f} x {math.degrees(cam.vfov):.3f} deg '
              f'model={cam.origin}', flush=True)
    rgb, depth = cameras['rgb'], cameras['depth']
    project = Registration(depth, rgb)
    pairs = Pairs(args.sync_ms)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = rclpy.create_node('x500_depth_registration')
    qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
    infos = {k: node.create_publisher(CameraInfo, f'/camera/{k}/camera_info', qos) for k in TOPICS}
    output = node.create_publisher(Image, OUTPUT, qos)
    # Calibration never changes in this rig. Only the exposure header varies.
    templates = {}
    opened = False
    last = time.monotonic()
    count = 0

    def receive(name, msg):
        nonlocal opened, last, count
        try:
            pixels(msg, name, cameras[name])
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=3.)
            return
        if name not in templates:
            templates[name] = camera_info(cameras[name], msg.header)
        templates[name].header = msg.header
        infos[name].publish(templates[name])
        pair = pairs.add(name, msg)
        if pair is None:
            return
        color, raw = pair
        result = Image(header=color.header, height=rgb.height, width=rgb.width,
                       encoding='32FC1', step=4*rgb.width, is_bigendian=0)
        # Write the projection directly into the outgoing ROS byte array.
        storage = result.data
        storage.append(0)
        storage *= result.step*result.height
        z = np.ndarray((rgb.height, rgb.width), dtype='<f4', buffer=result.data)
        project(pixels(raw, 'depth', depth), out=z)
        output.publish(result)
        count += 1
        last = time.monotonic()
        if count == 1 or count % 150 == 0:
            node.get_logger().info(f'{OUTPUT} pairs={count} skew={abs(stamp(color)-stamp(raw))/1e6:.2f} ms')
        if not args.headless:
            if not opened:
                cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
                cv2.resizeWindow(WINDOW, 1120, 420)
                opened = True
            image = pixels(color, 'rgb', rgb)
            if color.encoding == 'rgb8':
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            cv2.imshow(WINDOW, preview(image, z, depth.near, depth.far))

    try:
        for name, topic in TOPICS.items():
            node.create_subscription(Image, topic, lambda msg, k=name: receive(k, msg), qos)
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if opened and (cv2.waitKey(1) & 255 in (27, ord('q')) or
                           cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1):
                break
            if time.monotonic()-last > 5:
                node.get_logger().warning(f'Waiting for synchronized RGB and depth. '
                                          f'Last input stamps (ns): {pairs.last}')
                last = time.monotonic()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if opened:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
