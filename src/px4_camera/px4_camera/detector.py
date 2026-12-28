"""Subscribe to the X500 camera and publish annotated BGR images."""
import argparse
from collections import deque
import signal
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from .yolo import Yolo

TITLE = 'YOLOX | X500 | Q to quit'


def bgr_image(msg):
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Unsupported camera encoding: {msg.encoding}')
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    pixels = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else pixels.copy()


class FrameRate:
    """Rolling rate of processed frames, including camera wait time."""
    def __init__(self):
        self.times = deque()

    def update(self, now):
        if self.times and now - self.times[-1] > 2:
            self.times.clear()
        self.times.append(now)
        while len(self.times) > 2 and self.times[1] < now - 1:
            self.times.popleft()
        elapsed = now - self.times[0]
        return (len(self.times) - 1) / elapsed if elapsed else 0.0


def annotate(image, detections, fps=0.0, backend='CPU'):
    people = sum(label == 'person' for label, _, _ in detections)
    height, width = image.shape[:2]
    summary = (f'{fps:.1f} FPS    {width}x{height}    {backend}    '
               f'People: {people}    Vehicles: {len(detections) - people}')
    for label, score, (x, y, right, bottom) in detections:
        color = (130, 245, 65) if label == 'person' else (0, 190, 255)
        cv2.rectangle(image, (x, y), (right, bottom), color, 2)
        text = f'{label} {score:.0%}'
        width = cv2.getTextSize(text, 0, .55, 2)[0][0] + 10
        left = max(0, min(x, image.shape[1] - width))
        top = bottom if label == "person" and bottom + 25 < image.shape[0] else max(0, y - 26)
        cv2.rectangle(image, (left, top), (left + width, top + 24), color, -1)
        cv2.putText(image, text, (left + 5, top + 18), 0, .55, (15, 20, 25), 2, cv2.LINE_AA)
    # Draw the status strip last, above any boxes at the upper edge.
    scale = min(0.85, width / 1100)
    text_width = cv2.getTextSize(summary, 0, scale, 2)[0][0]
    cv2.rectangle(image, (12, 12), (text_width + 40, 60), (32, 27, 20), -1)
    cv2.putText(image, summary, (26, 45), 0, scale, (255, 255, 255), 2, cv2.LINE_AA)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model')
    parser.add_argument('--device', choices=['auto', 'gpu', 'cpu'], default='auto')
    parser.add_argument('--confidence', type=float, default=.50)
    parser.add_argument('--headless', action='store_true', help='Publish without a window')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not 0 < args.confidence <= 1:
        parser.error('confidence must be above 0 and at most 1')
    cv2.setNumThreads(4)
    model = Yolo(args.model, args.device)
    rate = FrameRate()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('x500_yolo')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    output = node.create_publisher(Image, '/camera/yolo/image', qos)
    last_frame = time.monotonic()
    last_report = 0.0
    opened = False
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    # Finish the current frame before destroying the ROS publisher.
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    def process(msg):
        nonlocal last_frame, last_report, opened
        image = bgr_image(msg)
        detections = model.detect(image, args.confidence)
        summary = annotate(image, detections, rate.update(time.monotonic()), model.backend)
        result = Image(header=msg.header, width=msg.width, height=msg.height,
                       encoding='bgr8', step=msg.width * 3)
        result.data.frombytes(image.tobytes())
        output.publish(result)
        last_frame = time.monotonic()
        if last_frame - last_report >= 2:
            node.get_logger().info(summary)
            last_report = last_frame
        if not args.headless:
            if not opened:
                cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
                cv2.resizeWindow(TITLE, 800, 600)
                opened = True
            cv2.imshow(TITLE, image)

    node.create_subscription(Image, '/camera/image_raw', process, qos)
    node.get_logger().info('/camera/image_raw -> YOLOX-S -> /camera/yolo/image')
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if opened and (cv2.waitKey(1) & 255 in (27, ord('q')) or
                           cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1):
                break
            if time.monotonic() - last_frame > 5:
                node.get_logger().warning('Waiting for /camera/image_raw. Start ./scripts/view.sh')
                last_frame = time.monotonic()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if opened:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
