#!/usr/bin/python3
"""Verify two live pose streams against the same RGB timestamps without commanding SITL."""
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from sensor_msgs.msg import CameraInfo
from px4_camera_interfaces.msg import CameraObjectArray, DronePose
from px4_geolocation.registration_node import stamp


def main():
    rclpy.init()
    node = rclpy.create_node('check_drone_pose')
    frames, estimates, references, objects = {}, {}, {}, {}
    for topic, kind, store in [
        ('/camera/rgb/camera_info', CameraInfo, frames),
        ('/localization/drone_pose', DronePose, estimates),
        ('/localization/drone_pose/truth', DronePose, references),
        ('/localization/objects/camera', CameraObjectArray, objects),
    ]:
        node.create_subscription(kind, topic, lambda m, s=store: s.update({stamp(m): m}), QOS)
    end = time.monotonic()+15
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    common = sorted(frames.keys() & estimates.keys() & references.keys())
    print(f'RGB={len(frames)} PX4={len(estimates)} Gazebo={len(references)} '
          f'matched={len(common)} with localization={len(objects.keys() & set(common))}')
    if len(common) < 10:
        raise SystemExit('Insufficient matches. Check agent, registration and both pose nodes.')
    angles, gaps = [], []
    for t in common:
        est, ref = estimates[t], references[t]
        if not (est.estimator_healthy and est.velocity_valid and est.global_valid):
            raise SystemExit('Expected healthy PX4 state with a global fix in Baylands')
        quats = []
        for msg, frame in [(est, 'px4_local_enu'), (ref, 'baylands_enu')]:
            p, a = msg.pose.position, msg.pose.orientation
            q = np.array([a.x, a.y, a.z, a.w])
            if (msg.header.frame_id != frame or not np.isfinite([p.x, p.y, p.z]).all()
                    or not np.isclose(np.linalg.norm(q), 1)
                    or not 0 <= msg.interpolation_gap_s <= .1):
                raise SystemExit('Invalid frame, position, quaternion or time gap')
            quats.append(q)
            gaps.append(msg.interpolation_gap_s)
        angles.append(np.degrees(2*np.arccos(min(1., abs(np.dot(*quats))))))
    print(f'Max interpolation gap {max(gaps)*1000:.1f} ms, '
          f'median attitude difference {np.median(angles):.3f} deg')
    if np.median(angles) > 10:
        raise SystemExit('Check frame conventions or estimator alignment')
    print('PASS: synchronized X500 pose streams')


if __name__ == '__main__':
    main()
