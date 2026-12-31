"""Read-only SITL drone state at registered RGB exposure times."""
import argparse
from collections import deque
from functools import partial
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from sensor_msgs.msg import CameraInfo
from px4_camera_interfaces.msg import DronePose

from .drone_pose import SECOND, State
from .registration_node import FRAMES, stamp


def subscribe_px4(node, state):
    try:
        from px4_msgs import msg as px
    except ImportError:
        raise SystemExit('Missing px4_msgs. Set PX4_ROS_WS and run scripts/pose.sh.')
    for topic, kind, key in [
        ('timesync_status', px.TimesyncStatus, 'sync'),
        ('vehicle_local_position', px.VehicleLocalPosition, 'motion'),
        ('vehicle_attitude', px.VehicleAttitude, 'orientation'),
        ('vehicle_global_position', px.VehicleGlobalPosition, 'fix'),
        ('estimator_status_flags', px.EstimatorStatusFlags, 'health'),
    ]:
        version = getattr(kind, 'MESSAGE_VERSION', 0)
        name = '/fmu/out/' + topic + (f'_v{version}' if version else '')
        callback = state.sync if key == 'sync' else partial(state.update, key)
        node.create_subscription(kind, name, callback, QOS)


def subscribe_truth(queue):
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V

    def receive(msg):
        for pose in msg.pose:
            if pose.name == 'x500_mono_cam_0':
                p, q = pose.position, pose.orientation
                queue.append((msg.header.stamp.sec*SECOND + msg.header.stamp.nsec,
                              np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])))
                break

    gz = Node()
    topic = '/world/baylands/dynamic_pose/info'
    if not gz.subscribe(Pose_V, topic, receive):
        raise SystemExit('Cannot subscribe to ' + topic)
    return gz, topic


def message(header, sample, truth):
    motion, q, gap, fix, age, reference = sample
    out = DronePose()
    out.header.stamp = header.stamp
    out.header.frame_id = 'baylands_enu' if truth else 'px4_local_enu'
    p, a, v = out.pose.position, out.pose.orientation, out.velocity_enu
    p.x, p.y, p.z = map(float, motion[:3])
    a.x, a.y, a.z, a.w = map(float, q)
    out.velocity_valid = out.estimator_healthy = not truth
    v.x, v.y, v.z = (float('nan'),)*3 if truth else map(float, motion[3:])
    out.global_valid = fix is not None
    out.latitude_deg, out.longitude_deg, out.altitude_amsl_m = fix or (float('nan'),)*3
    out.global_age_s = age/SECOND if fix else float('nan')
    out.reference_valid = reference is not None
    (out.reference_latitude_deg, out.reference_longitude_deg,
     out.reference_altitude_amsl_m) = reference or (float('nan'),)*3
    out.interpolation_gap_s = gap/SECOND
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--truth', action='store_true', help='Separate Baylands X500 reference only')
    truth = parser.parse_args(rclpy.utilities.remove_ros_args()[1:]).truth
    rclpy.init()
    node = rclpy.create_node('x500_pose_truth' if truth else 'x500_pose')
    topic = '/localization/drone_pose' + ('/truth' if truth else '')
    pub = node.create_publisher(DronePose, topic, QOS)
    state = State()
    pending, queue = deque(maxlen=16), deque(maxlen=256)
    if truth:
        gz, gz_topic = subscribe_truth(queue)
    else:
        subscribe_px4(node, state)
    last_camera = -1
    last_report = time.monotonic()
    count = 0

    def camera(info):
        nonlocal last_camera
        t = stamp(info)
        if info.header.frame_id != FRAMES['rgb'] or t <= 0:
            return
        if t < last_camera - SECOND:
            state.__init__()
            pending.clear()
            queue.clear()
            last_camera = -1
        if t > last_camera:
            pending.append((t, info.header, time.monotonic()))
            last_camera = t

    def tick():
        nonlocal last_report, count
        now = time.monotonic()
        while queue:
            t, p, q = queue.popleft()
            valid = np.isfinite(p).all() and .95 < np.linalg.norm(q) < 1.05
            state.motion.add(t, p if valid else None)
            state.orientation.add(t, q/np.linalg.norm(q) if valid else None)
        for _ in range(len(pending)):
            t, header, received = pending.popleft()
            if now-received > .35 or last_camera-t > SECOND//3:
                continue
            sample = state.at(t, truth)
            if sample is None:
                # Wait for the next sample without blocking newer frames forever.
                if (not state.motion.samples or not state.orientation.samples or
                        min(state.motion.samples[-1][0], state.orientation.samples[-1][0]) < t):
                    pending.appendleft((t, header, received))
                    break
                continue
            out = message(header, sample, truth)
            pub.publish(out)
            count += 1
            last_report = now
            if count == 1 or count % 100 == 0:
                p = out.pose.position
                node.get_logger().info(f'{topic} frames={count} t={t/SECOND:.3f} '
                                       f'ENU=({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) '
                                       f'gap={out.interpolation_gap_s*1000:.1f} ms')
        if now-last_report > 5:
            last_report = now
            node.get_logger().warning(f'Waiting for aligned {topic}. RGB ns={last_camera}, '
                                      f'sync ns={state.sync_time}, positions={len(state.motion.samples)}, '
                                      f'attitudes={len(state.orientation.samples)}')

    node.create_subscription(CameraInfo, '/camera/rgb/camera_info', camera, QOS)
    node.create_timer(.01, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if truth:
            gz.unsubscribe(gz_topic)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
