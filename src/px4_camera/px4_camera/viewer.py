"""Relay the latest Gazebo frame to ROS 2 and optionally display it."""
import argparse
import signal
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

from .camera import Camera, camera_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    # Finish the current publish before invalidating the ROS context.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    ros = rclpy.create_node("x500_front_camera")
    pub = ros.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
    camera = Camera()
    print("Gazebo camera", camera.topic, flush=True)
    title = "X500 front camera | Q to quit"
    last = time.monotonic()
    first = True
    try:
        while not stopping and rclpy.ok():
            if not args.headless and not first:
                if cv2.waitKey(1) & 255 in (27, ord("q")):
                    break
                if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                    break
            raw = camera.read()
            if raw is None:
                if time.monotonic() - last > 8:
                    print("Waiting for frames. Check Gazebo is playing.", flush=True)
                    last = time.monotonic()
                continue
            last = time.monotonic()
            pixels = raw.data
            publish = pub.get_subscription_count() > 0
            msg = camera_message(raw, pixels, publish)
            if publish:
                pub.publish(msg)
            if first:
                print(f"Streaming {raw.width}x{raw.height} {msg.encoding} on /camera/image_raw", flush=True)
                if not args.headless:
                    scale = min(1.0, 800 / raw.width, 600 / raw.height)
                    cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
                    cv2.resizeWindow(title, round(raw.width * scale), round(raw.height * scale))
                first = False
            if not args.headless:
                rows = np.frombuffer(pixels, np.uint8).reshape(raw.height, raw.step)
                view = rows[:, :raw.width*3].reshape(raw.height, raw.width, 3)
                cv2.imshow(title, cv2.cvtColor(view, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else view)
    except KeyboardInterrupt:
        pass
    finally:
        camera.close()
        if not args.headless:
            cv2.destroyAllWindows()
        ros.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
