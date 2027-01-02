"""Compare matched live ENU and simulated geographic messages with Gazebo Math."""
from collections import Counter
from math import degrees, radians, isnan
import os
from pathlib import Path
import time

from gz.math7 import Angle, SphericalCoordinates as S, Vector3d
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from px4_camera_interfaces.msg import GeographicObjectArray, WorldObjectArray
from px4_geolocation.geographic import Geographic
from px4_geolocation.geographic_node import INPUT, OUTPUT
from px4_geolocation.registration_node import stamp
from px4_geolocation.world_geometry import baylands_origin


def main():
    origin = baylands_origin(Path(os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot')))
    lat, lon, h = origin
    gz = S(S.EARTH_WGS84, Angle(radians(lat)), Angle(radians(lon)), h, Angle(0))
    converter = Geographic(origin)
    rclpy.init()
    node = rclpy.create_node('check_simulated_geographic')
    world, geographic = {}, {}
    for topic, kind, store in [(INPUT, WorldObjectArray, world),
                               (OUTPUT, GeographicObjectArray, geographic)]:
        node.create_subscription(kind, topic, lambda m, s=store: s.update({stamp(m): m}), QOS)
    end = time.monotonic()+15
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    stamps = sorted(world.keys() & geographic.keys())
    tracks, errors = Counter(), []
    for t in stamps:
        src, result = world[t], geographic[t]
        assert result.simulated and result.header == src.header and src.enabled == result.enabled
        assert len(src.objects) == len(result.objects)
        for item, obj in zip(src.objects, result.objects):
            box = item.camera.box
            assert (obj.track_id, obj.label, obj.confidence) == (box.track_id, box.label, box.confidence)
            coords = obj.latitude_deg, obj.longitude_deg, obj.altitude_ellipsoid_m
            if not item.valid or not box.track_id:
                assert not obj.valid and all(map(isnan, coords))
                continue
            assert obj.valid
            p = item.position
            xyz = p.x, p.y, p.z
            # LOCAL2 avoids the known legacy LOCAL axis inversion in Gazebo Math.
            ref = gz.position_transform(Vector3d(*xyz), S.LOCAL2, S.SPHERICAL)
            np.testing.assert_allclose(coords[:2], [degrees(ref.x()), degrees(ref.y())],
                                       rtol=0, atol=1e-8)
            assert abs(coords[2]-ref.z()) < .001
            errors.append(np.linalg.norm(np.array(converter.to_enu(*coords))-xyz))
            tracks[(obj.track_id, obj.label)] += 1
    print(f'Matched frames={len(stamps)}, valid samples={len(errors)}, tracks={dict(tracks)}')
    if len(stamps) < 10 or not errors:
        raise SystemExit('Enable tracking with targets in view and check both localization topics.')
    print(f'Max numerical round-trip residual={max(errors):.3g} m')
    assert max(errors) < 1e-5
    print('PASS: simulated WGS84 estimates agree with Gazebo Math on the same ENU inputs')


if __name__ == '__main__':
    main()
