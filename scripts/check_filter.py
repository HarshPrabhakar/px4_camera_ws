"""Passively compare the live raw and filtered topics on a stationary field scene."""
from collections import defaultdict
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from px4_camera_interfaces.msg import FilteredObject, FilteredObjectArray, WorldObjectArray
from px4_geolocation.filter_node import INPUT, OUTPUT
from px4_geolocation.registration_node import stamp


def xyz(point):
    return [point.x, point.y, point.z]


def main():
    raw, filtered = {}, {}
    rclpy.init()
    node = rclpy.create_node('check_filtered_positions')
    node.create_subscription(WorldObjectArray, INPUT, lambda m: raw.update({stamp(m): m}), qos)
    node.create_subscription(FilteredObjectArray, OUTPUT,
                             lambda m: filtered.update({stamp(m): m}) if not m.stream_stale else None, qos)
    end = time.monotonic()+15
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    tracks = defaultdict(list)
    speeds = []
    common = sorted(raw.keys() & filtered.keys())
    for t in common:
        src, dst = raw[t], filtered[t]
        assert src.header == dst.header and src.enabled == dst.enabled
        original = {o.camera.box.track_id: o for o in src.objects}
        for o in dst.objects:
            if o.state != FilteredObject.MEASURED:
                continue
            item = original[o.track_id]
            assert item.valid and item.camera.box.label == o.label and o.measurement_age_ms == 0
            assert np.linalg.eigvalsh(o.position_covariance.reshape(3, 3)).min() >= 0
            tracks[o.track_id].append([xyz(item.position), xyz(o.position)])
            if o.velocity_valid:
                assert np.isclose(o.speed_mps, np.linalg.norm(xyz(o.velocity)))
                speeds.append(o.speed_mps)
    if len(common) < 10 or not speeds:
        raise SystemExit('Need active tracking and both world and filtered topics.')
    changes = np.concatenate([np.diff(v, axis=0) for v in tracks.values() if len(v) > 1])
    rms = np.sqrt(np.mean(np.sum(changes**2, axis=2), axis=0))
    print('Matched frames', len(common), 'measurements per ID', {i: len(v) for i, v in tracks.items()})
    print('Raw, filtered position step RMS (m)', rms)
    print('Velocity samples', len(speeds), 'median speed (m/s)', np.median(speeds))
    print('PASS: exact ROS stamps, IDs, covariance and speed consistency')


if __name__ == '__main__':
    main()
