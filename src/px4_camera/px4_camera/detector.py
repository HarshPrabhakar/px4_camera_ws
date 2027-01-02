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
from px4_camera_interfaces.msg import CameraBox, CameraBoxArray

from .yolo import Yolo

TITLE = 'YOLOX | X500 | Q to quit'


def bgr_image(msg, pixels=None):
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Unsupported camera encoding: {msg.encoding}')
    rows = np.frombuffer(msg.data if pixels is None else pixels, np.uint8).reshape(msg.height, msg.step)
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


def annotate(image, detections, fps=0.0, backend='CPU', yolo_hz=None):
    people = sum(d[0] == 'person' for d in detections)
    height, width = image.shape[:2]
    summary = (f'{fps:.1f} FPS    {width}x{height}    {backend}    '
               f'People: {people}    Vehicles: {len(detections) - people}')
    if yolo_hz is not None:
        summary = (f'{fps:.1f} FPS  YOLO {yolo_hz:.1f} Hz  {width}x{height}  {backend}  '
                   f'People: {people}  Vehicles: {len(detections) - people}')
    for label, score, (x, y, right, bottom), *identity in detections:
        color = (130, 245, 65) if label == 'person' else (0, 190, 255)
        cv2.rectangle(image, (x, y), (right, bottom), color, 2)
        text = f'#{identity[0]} {label}' if identity else f'{label} {score:.0%}'
        label_width = cv2.getTextSize(text, 0, .55, 2)[0][0] + 10
        left = max(0, min(x, width - label_width))
        top = bottom if label == "person" and bottom + 25 < image.shape[0] else max(0, y - 26)
        cv2.rectangle(image, (left, top), (left + label_width, top + 24), color, -1)
        cv2.putText(image, text, (left + 5, top + 18), 0, .55, (15, 20, 25), 2, cv2.LINE_AA)
    # Draw the status strip last, above any boxes at the upper edge.
    font = cv2.FONT_HERSHEY_SIMPLEX
    unit_width = cv2.getTextSize(summary, font, 1, 2)[0][0]
    scale = min(1.25, (width - 56) / unit_width)
    (tw, th), baseline = cv2.getTextSize(summary, font, scale, 2)
    cv2.rectangle(image, (10, 10), (tw + 42, 38 + th + baseline), (32, 27, 20), -1)
    cv2.putText(image, summary, (26, 24 + th), font, scale, (255, 255, 255), 2, cv2.LINE_AA)
    return summary


def box_array(header, shape, boxes, enabled=True):
    msg = CameraBoxArray(header=header, height=shape[0], width=shape[1], enabled=enabled)
    for label, score, (x, y, right, bottom), *identity in boxes:
        msg.boxes.append(CameraBox(label=label, confidence=float(score),
                                   track_id=identity[0] if identity else 0,
                                   left=x, top=y, right=right, bottom=bottom))
    return msg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model')
    parser.add_argument('--source', choices=['ros', 'gazebo'], default='ros')
    parser.add_argument('--publish-raw', action='store_true',
                        help='Also bridge the selected Gazebo frames to /camera/image_raw')
    parser.add_argument('--person-memory', type=float, default=2.5, metavar='SECONDS',
                        help='Visual person recovery window (0.35–5 seconds, 0 for legacy ByteTrack)')
    parser.add_argument('--track', action='store_true', help='Async ByteTrack with per-session IDs')
    parser.add_argument('--switch', nargs='?', const='/dev/input/js0', metavar='DEVICE',
                        help='Learn an unused controller switch for AI on/off (default js0)')
    parser.add_argument('--switch-axis', type=int, metavar='N',
                        help='Use auxiliary axis N directly, with startup position OFF')
    parser.add_argument('--device', choices=['auto', 'gpu', 'cpu'], default='auto')
    parser.add_argument('--confidence', type=float, default=.50)
    parser.add_argument('--headless', action='store_true', help='Publish without a window')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if args.person_memory != 0 and not .35 <= args.person_memory <= 5:
        parser.error('Use --person-memory 0 or a value from 0.35 to 5 seconds')
    if not 0 < args.confidence <= 1:
        parser.error('confidence must be above 0 and at most 1')
    if args.publish_raw and args.source != 'gazebo':
        parser.error('--publish-raw needs --source gazebo')
    switch = None
    enabled = args.switch_axis is None
    if args.switch or args.switch_axis is not None:
        from .joystick import Switch
        try:
            switch = Switch(args.switch or "/dev/input/js0", args.switch_axis)
        except (OSError, ValueError, EOFError) as exc:
            raise SystemExit(f'Joystick setup failed: {exc}') from exc
    cv2.setNumThreads(4)
    if args.track:
        from .tracking import Tracking
        model = Tracking(args.model, args.device, args.confidence, args.person_memory)
    else:
        model = Yolo(args.model, args.device)
    rate = FrameRate()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('x500_yolo')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    output = node.create_publisher(Image, '/camera/yolo/image', qos)
    raw_boxes = node.create_publisher(CameraBoxArray, '/perception/detections', qos)
    tracks = node.create_publisher(CameraBoxArray, '/perception/tracks', qos) if args.track else None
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

    def publish_measurement(measured, shape):
        if measured is not None:
            header, boxes, confirmed = measured
            if enabled and args.track and args.person_memory:
                if model.tracker.ambiguous:
                    node.get_logger().warning(f'AMBIGUOUS — IDs withheld {sorted(model.tracker.ambiguous)}',
                                              throttle_duration_sec=1.)
                if model.tracker.recovered:
                    node.get_logger().info(f'RECOVERED visual IDs {sorted(model.tracker.recovered)}')
            # Tracking uses weaker candidates internally for association.
            if raw_boxes.get_subscription_count():
                strong = [box for box in boxes if box[1] >= args.confidence]
                raw_boxes.publish(box_array(header, shape, strong, enabled))
            if tracks is not None and tracks.get_subscription_count():
                tracks.publish(box_array(header, shape, confirmed, enabled))

    def process(msg, pixels=None):
        nonlocal last_frame, last_report, opened, enabled
        image = bgr_image(msg, pixels)
        if switch:
            active = switch.active()
            if enabled and not active and args.track:
                model.pause()
            if active != enabled:
                node.get_logger().info('AI ON' if active else 'AI OFF')
            enabled = active
        measured = None
        if not enabled:
            detections = []
            measured = msg.header, [], []
        elif args.track:
            stamp = msg.header.stamp
            timestamp = stamp.sec + stamp.nanosec * 1e-9
            detections = model.process(image, timestamp, msg.header)
            measured = model.completed
        else:
            detections = model.detect(image, args.confidence)
            measured = msg.header, detections, []
        publish_measurement(measured, image.shape)
        backend = model.backend
        if switch:
            backend = f'AI ON {backend}' if enabled else 'AI OFF'
        summary = annotate(image, detections, rate.update(time.monotonic()),
                           backend, model.hz if enabled and args.track else None)
        if enabled and args.track and args.person_memory and model.tracker.ambiguous:
            cv2.putText(image, 'AMBIGUOUS - ID withheld', (18, 90), 0, .75,
                        (0, 185, 255), 2, cv2.LINE_AA)
        if output.get_subscription_count():
            result = Image(header=msg.header, width=msg.width, height=msg.height,
                           encoding='bgr8', step=msg.width * 3)
            result.data.frombytes(memoryview(image).cast('B'))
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

    camera = None
    raw_pub = None
    try:
        if args.source == 'gazebo':
            from .camera import Camera, camera_message
            camera = Camera()
            if args.publish_raw:
                raw_pub = node.create_publisher(Image, '/camera/image_raw', qos)
            source = camera.topic
        else:
            sub = node.create_subscription(Image, '/camera/image_raw', process, qos)
            if args.track and switch is None:
                # Keep controller-driven paths tied to their existing switch checks.
                def drain():
                    if model.worker is not None and model.busy:
                        model.collect(model.last_stamp)
                        publish_measurement(model.completed, model.frame.shape)
                node.create_timer(.004, drain)
            source = sub.topic_name
        node.get_logger().info(f'{source} -> YOLOX-S -> {output.topic_name}')
        last_ui = 0.
        while not stopping and rclpy.ok():
            if camera is None:
                rclpy.spin_once(node, timeout_sec=.05)
            else:
                raw = camera.read()
                if raw is not None:
                    pixels = raw.data
                    publish = raw_pub is not None and raw_pub.get_subscription_count() > 0
                    msg = camera_message(raw, pixels, publish)
                    if publish:
                        raw_pub.publish(msg)
                    process(msg, pixels)
            if opened and (last_frame > last_ui or time.monotonic()-last_ui > .05):
                last_ui = time.monotonic()
                if (cv2.waitKey(1) & 255 in (27, ord('q')) or
                        cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1):
                    break
            if time.monotonic() - last_frame > 5:
                node.get_logger().warning(f'Waiting for {source}')
                last_frame = time.monotonic()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if switch:
            switch.close()
        if camera is not None:
            camera.close()
        if args.track:
            model.close()
        if opened:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
