"""Relay native Gazebo depth from the original X500 to ROS 2."""
import signal
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

from .camera import Camera

MODEL = 'x500_mono_cam_0'
GZ_TOPIC = f'/{MODEL}/d435/depth/image'
SOURCE = f'{MODEL}::camera_link::d435_depth'
ROS_TOPIC = '/camera/depth/image_raw'


def depth_message(raw):
    frames = [s for entry in raw.header.data if entry.key == 'frame_id' for s in entry.value]
    if frames != [SOURCE]:
        raise ValueError(f'Expected {SOURCE}, received {frames}')
    enum = raw.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
    if raw.pixel_format_type != enum.values_by_name['R_FLOAT32'].number:
        raise ValueError('Expected a Gazebo R_FLOAT32 depth image')
    data = raw.data
    if not raw.width or not raw.height or raw.step < 4 * raw.width or len(data) != raw.height * raw.step:
        raise ValueError('Invalid depth dimensions or row stride')
    # Both endpoints run on the same little-endian Ubuntu host.
    msg = Image(width=raw.width, height=raw.height, encoding='32FC1',
                is_bigendian=0, step=raw.step)
    msg.header.frame_id = 'x500_d435_depth_optical'
    msg.header.stamp.sec = raw.header.stamp.sec
    msg.header.stamp.nanosec = raw.header.stamp.nsec
    msg.data.frombytes(data)
    return msg


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('x500_depth_bridge')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    pub = node.create_publisher(Image, ROS_TOPIC, qos)
    camera = Camera(topic=GZ_TOPIC)
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    last = time.monotonic()
    first = True
    try:
        while not stopping and rclpy.ok():
            raw = camera.read(timeout=.1)
            if raw is None:
                if time.monotonic() - last > 5:
                    node.get_logger().warning(f'Waiting for {GZ_TOPIC}. Check Gazebo and the mount.')
                    last = time.monotonic()
                continue
            last = time.monotonic()
            msg = depth_message(raw)
            pub.publish(msg)
            if first:
                node.get_logger().info(f'{SOURCE} -> {pub.topic_name}  {msg.width}x{msg.height}  32FC1 metres')
                first = False
    finally:
        camera.close()
        node.destroy_node()
        rclpy.try_shutdown()
        del camera
        time.sleep(.5)


if __name__ == '__main__':
    main()
