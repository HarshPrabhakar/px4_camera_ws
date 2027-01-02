"""Geometry, synchronization and ROS encoding checks without a running graph."""
from dataclasses import replace
import math
import os
from pathlib import Path

import numpy as np
import pytest
from sensor_msgs.msg import Image

from px4_geolocation.camera_geometry import Camera, load_rig
from px4_geolocation.depth_registration import Registration, sample_box
from px4_geolocation.registration_node import FRAMES, Pairs, camera_info, pixels


ROOT = Path(__file__).resolve().parents[3]
RIG = ROOT/'models/x500_mono_cam_d435/model.sdf'
PX4 = os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot')
SMALL = Camera(8, 6, math.pi/2, .3, 20., (0., 0., 0.))


def test_mount_and_intrinsics():
    cameras = load_rig(PX4, RIG)
    rgb, depth = cameras['rgb'], cameras['depth']
    assert rgb.focal == pytest.approx(539.93637)
    assert depth.focal == pytest.approx(446.80277)
    assert math.degrees(rgb.vfov) == pytest.approx(83.274, abs=.001)
    assert math.degrees(depth.vfov) == pytest.approx(56.485, abs=.001)
    assert cameras['left'] == depth
    assert np.linalg.norm(np.subtract(depth.origin, cameras['right'].origin)) == pytest.approx(.05)
    np.testing.assert_allclose(rgb.transform_to(depth)[:3, 3], [.025, -.035, -.016])
    np.testing.assert_allclose(rgb.transform_to(depth) @ depth.transform_to(rgb), np.eye(4))
    assert rgb.origin == pytest.approx([.12, .03, .242])


def test_reject_rotated_rig(tmp_path):
    rig = tmp_path/'rig.sdf'
    rig.write_text(RIG.read_text().replace('-0.035 0 0 0', '-0.035 0 0 1'))
    with pytest.raises(ValueError, match='parallel'):
        load_rig(PX4, rig)


def test_identity_and_bad_values():
    z = np.ones((6, 8), np.float32)
    z[0] = [np.inf, -np.inf, np.nan, .3, 20, 0, -1, 21]
    output = Registration(SMALL, SMALL)(z)
    assert np.isnan(output[0]).all()
    np.testing.assert_array_equal(output[1:], z[1:])
    with pytest.raises(ValueError):
        Registration(SMALL, SMALL)(z.T)


def test_occlusion_keeps_nearest_in_either_order():
    dst = replace(SMALL, width=2, height=2)
    for values in ([3., 1.], [1., 3.]):
        z = np.zeros((6, 8), dtype='f')
        z[3, 3:5] = values
        output = Registration(SMALL, dst)(z)
        assert output[1, 1] == 1
        assert np.isfinite(output).sum() == 1


def test_parallax_and_axial_distance():
    cameras = load_rig(PX4, RIG)
    project = Registration(cameras['depth'], cameras['rgb'])
    for z, location in [(1., (499, 627)), (10., (482, 639))]:
        depth = np.zeros((480, 848), dtype='f')
        depth[240, 424] = z
        registered = project(depth)
        assert registered[location] == pytest.approx(z+.016)
        assert registered.shape == (960, 1280)
        assert np.isfinite(registered).sum() == 1


def test_sample_rejects_outliers_background_and_missing_depth():
    z = np.full((30, 30), 15., dtype='f')
    z[10:20, 10:20] = 4.
    z[11, 10:13] = [np.nan, np.inf, 19.]
    assert sample_box(z, (0, 0, 30, 30)) == (4., 97)
    assert sample_box(z, (-1, 0, 8, 8)) is None
    z[10:20, 10:20] = np.nan
    assert sample_box(z, (0, 0, 30, 30)) is None


def image(ms):
    msg = Image()
    msg.header.stamp.nanosec = ms*1_000_000
    return msg


def test_skew_reuse_and_time_reset():
    pairs = Pairs(17)
    assert pairs.add('rgb', image(10)) is None
    assert pairs.add('depth', image(28)) is None
    rgb, depth = pairs.add('rgb', image(42))
    assert (rgb.header.stamp.nanosec, depth.header.stamp.nanosec) == (42000000, 28000000)
    assert pairs.add('depth', image(28)) is None
    pairs.add('rgb', image(75))
    assert pairs.add('rgb', image(0)) is None
    assert pairs.add('depth', image(0)) is not None
    for n in range(1, 50):
        pairs.add('rgb', image(n))
    assert len(pairs.queues['rgb']) == 4


def test_padded_big_endian_and_info():
    msg = image(1)
    msg.width, msg.height, msg.step = 8, 6, 36
    msg.encoding, msg.is_bigendian = '32FC1', 1
    msg.header.frame_id = FRAMES['depth']
    msg.data = np.arange(54, dtype='>f4').tobytes()
    assert pixels(msg, 'depth', SMALL)[1, 0] == 9.
    info = camera_info(SMALL, msg.header)
    assert info.header == msg.header
    np.testing.assert_allclose(info.p.reshape(3, 4)[:, :3], SMALL.matrix)
    msg.step = 30
    with pytest.raises(ValueError):
        pixels(msg, 'depth', SMALL)


def test_projection_in_place_preserves_ros_bytes_and_clears_holes():
    project = Registration(SMALL, SMALL)
    z = np.ones((6, 8), dtype='f')
    msg = Image()
    msg.data.frombytes(z.tobytes())
    buf = np.ndarray(z.shape, dtype='<f4', buffer=msg.data)
    z[0] = np.nan
    assert project(z, out=buf) is buf
    np.testing.assert_array_equal(np.frombuffer(msg.data, '<f4').reshape(z.shape), project(z))
    with pytest.raises(ValueError):
        project(z, out=buf[:, ::-1])
