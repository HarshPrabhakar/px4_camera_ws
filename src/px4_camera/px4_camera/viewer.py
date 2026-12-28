"""Relay the latest Gazebo frame to ROS 2 and display it locally."""
from .topics import discover
from collections import deque
import time
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image as GzImage


def main():
    rclpy.init()
    ros = rclpy.create_node("x500_front_camera")
    pub = ros.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
    transport = Node()
    frames = deque(maxlen=1)
    topic = discover()
    print("Gazebo camera", topic, flush=True)
    if not transport.subscribe(GzImage, topic, frames.append):
        raise RuntimeError("Gazebo subscription failed")
    title = "X500 front camera | Q to quit"
    last = time.monotonic()
    count = 0
    try:
        while rclpy.ok():
            if cv2.waitKey(1) & 255 in (27, ord("q")):
                break
            if count and cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break
            if not frames:
                if time.monotonic() - last > 8:
                    print("Waiting for frames. Check Gazebo is playing.", flush=True)
                    last = time.monotonic()
                time.sleep(.005)
                continue
            raw = frames.pop()
            last = time.monotonic()
            fmt = raw.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type.values_by_number[raw.pixel_format_type].name
            encoding = {"RGB_INT8": "rgb8", "BGR_INT8": "bgr8"}[fmt]
            msg = Image(width=raw.width, height=raw.height, step=raw.step, encoding=encoding)
            msg.header.frame_id = "x500_front_optical"
            msg.header.stamp.sec = raw.header.stamp.sec
            msg.header.stamp.nanosec = raw.header.stamp.nsec
            msg.data.frombytes(raw.data)
            pub.publish(msg)
            pixels = np.frombuffer(raw.data, np.uint8).reshape(raw.height, raw.step)
            view = pixels[:, :raw.width*3].reshape(raw.height, raw.width, 3)
            if count == 0:
                # Set the initial size once so later frames respect manual resizing.
                scale = min(1.0, 800 / raw.width, 600 / raw.height)
                cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
                cv2.resizeWindow(title, round(raw.width * scale), round(raw.height * scale))
            cv2.imshow(title, cv2.cvtColor(view, cv2.COLOR_RGB2BGR) if encoding == "rgb8" else view)
            count += 1
            if count == 1:
                print(f"Streaming {raw.width}x{raw.height} {encoding} on /camera/image_raw", flush=True)
    finally:
        transport.unsubscribe(topic)
        cv2.destroyAllWindows()
        ros.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
