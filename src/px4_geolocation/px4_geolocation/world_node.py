"""Read-only world localization using an estimator-only TF2 buffer."""
import argparse
import os
from pathlib import Path
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data as QOS
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException
from px4_camera_interfaces.msg import CameraObjectArray, DronePose, WorldObjectArray

from .localization_node import ExactFrames, OBJECTS
from .registration_node import stamp
from .world_geometry import (LOCAL, RGB, WORLD, calibration, mount_transform,
                             pose_transforms, project)

OUTPUT = '/localization/objects/world'


class WorldFrames:
    def __init__(self, origin, mount):
        self.origin = origin
        self.mount = mount_transform(mount)
        self.buffer = Buffer(cache_time=Duration(seconds=2))
        self.reset()

    def reset(self):
        self.buffer.clear()
        self.buffer.set_transform_static(self.mount, 'x500_mount')
        self.join = ExactFrames(('pose', 'camera'), capacity=32,
                                frames={'pose': LOCAL, 'camera': RGB})

    def add(self, key, msg, broadcast=None):
        t = stamp(msg)
        if t <= 0 or msg.header.frame_id != self.join.frames[key]:
            raise ValueError('Unexpected input frame or zero exposure timestamp')
        if t < self.join.latest.get(key, t):
            self.reset()
        if key == 'pose':
            transforms = pose_transforms(msg, self.origin)
            for tf in transforms:
                self.buffer.set_transform(tf, 'px4_estimator')
            if broadcast:
                broadcast(transforms)
        pair = self.join.add(key, msg)
        if pair:
            _, camera = pair
            tf = self.buffer.lookup_transform(WORLD, RGB, Time.from_msg(camera.header.stamp))
            return project(camera, tf)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4', type=Path, default=os.environ.get('PX4_DIR', Path.home()/'src/PX4-Autopilot'))
    parser.add_argument('--rig', type=Path, required=True)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    origin, mount = calibration(args.px4, args.rig)
    rclpy.init()
    node = rclpy.create_node('x500_world_objects')
    frames = WorldFrames(origin, mount)
    static = StaticTransformBroadcaster(node)
    static.sendTransform(frames.mount)
    dynamic = TransformBroadcaster(node)
    pub = node.create_publisher(WorldObjectArray, OUTPUT, QOS)
    last = time.monotonic()
    count = 0

    def receive(key, msg):
        nonlocal last, count
        try:
            result = frames.add(key, msg, dynamic.sendTransform)
        except (ValueError, TransformException) as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=3.)
            return
        if result is None:
            return
        pub.publish(result)
        last = time.monotonic()
        count += 1
        if count == 1 or count % 30 == 0:
            values = []
            for obj in result.objects:
                b, p = obj.camera.box, obj.position
                xyz = f'({p.x:.2f}, {p.y:.2f}, {p.z:.2f})' if obj.valid else 'invalid'
                values.append(f'#{b.track_id} {b.label} {xyz}')
            node.get_logger().info(f'{OUTPUT} frames={count} ENU metres ' + ' '.join(values))

    def monitor():
        if time.monotonic()-last > 5:
            node.get_logger().warning(f'Waiting for exact PX4 and camera stamps {frames.join.latest}',
                                      throttle_duration_sec=5.)

    node.create_subscription(DronePose, '/localization/drone_pose', lambda m: receive('pose', m), QOS)
    node.create_subscription(CameraObjectArray, OBJECTS, lambda m: receive('camera', m), QOS)
    node.create_timer(2., monitor)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
