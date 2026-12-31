"""Exercise camera optical signs, ID stability and temporal isolation."""
from math import atan, hypot, isnan

import numpy as np
import pytest
from sensor_msgs.msg import Image, CameraInfo
from px4_camera_interfaces.msg import CameraBox, CameraBoxArray

from px4_geolocation.localization_node import ExactFrames
from px4_geolocation.object_localization import localize

LIMITS = (.316, 20.016)


def inputs(z=4.):
    depth = Image(width=120, height=60, step=480, encoding='32FC1')
    depth.header.frame_id = 'x500_front_optical'
    depth.header.stamp.nanosec = 12345
    depth.data = np.full((60, 120), z, dtype='<f4').tobytes()
    info = CameraInfo(width=120, height=60)
    info.header.frame_id = depth.header.frame_id
    info.header.stamp.nanosec = depth.header.stamp.nanosec
    info.k = np.array([80., 0., 60., 0., 80., 30., 0., 0., 1.])
    boxes = CameraBoxArray(header=depth.header, width=120, height=60, enabled=True)
    boxes.boxes.append(CameraBox(track_id=18, label='person', confidence=.91,
                                 left=10, right=30, top=10, bottom=30))
    boxes.boxes.append(CameraBox(track_id=2, label='truck', confidence=.85,
                                 left=90, right=110, top=30, bottom=50))
    return boxes, depth, info


def test_two_ids_optical_geometry_and_range():
    boxes, depth, info = inputs()
    pixels = np.frombuffer(depth.data, '<f4').reshape(60, 120)
    pixels[:, 60:] = 8
    pixels[20, 20] = 17
    output = localize(boxes, depth, info, LIMITS)
    a, b = output.objects
    assert output.header == boxes.header
    assert a.box.track_id == 18 and b.box.track_id == 2
    assert a.valid and b.valid
    assert (a.u, a.v) == (20., 20.)
    assert (a.position.x, a.position.y, a.position.z) == (-2., -.5, 4.)
    assert a.range_m == pytest.approx(hypot(2, .5, 4))
    assert a.horizontal_m == pytest.approx(hypot(2, 4))
    assert (b.position.x, b.position.y, b.position.z) == (4., 1., 8.)
    assert b.horizontal_rad == pytest.approx(atan(.5))
    assert b.vertical_rad == pytest.approx(atan(.125))
    assert b.range_m > b.position.z


@pytest.mark.parametrize('z', [0, -1, np.nan, np.inf, .2, 25])
def test_invalid_depth_preserves_id_only(z):
    boxes, depth, info = inputs(z)
    np.frombuffer(depth.data, '<f4').reshape(60, 120)[:, 60:] = 5.
    invalid, valid = localize(boxes, depth, info, LIMITS).objects
    assert valid.valid and valid.box.track_id == 2
    assert not invalid.valid and invalid.box.track_id == 18 and invalid.inliers == 0
    assert all(map(isnan, [invalid.position.x, invalid.position.y, invalid.position.z,
                           invalid.range_m, invalid.horizontal_m]))


def test_ambiguous_depth_and_switch_off():
    boxes, depth, info = inputs()
    np.frombuffer(depth.data, '<f4').reshape(60, 120)[:, :20] = 12.
    assert not localize(boxes, depth, info, LIMITS).objects[0].valid
    boxes.enabled = False
    assert not localize(boxes, depth, info, LIMITS).objects


@pytest.mark.parametrize('mismatch', ['time', 'frame', 'focal', 'size', 'encoding', 'id'])
def test_reject_mismatch(mismatch):
    boxes, depth, info = inputs()
    if mismatch == 'frame':
        info.header.frame_id = 'unrelated'
    elif mismatch == 'time':
        info.header.stamp.nanosec += 1
    elif mismatch == 'size':
        boxes.width += 2
    elif mismatch == 'encoding':
        depth.encoding = '16UC1'
    elif mismatch == 'id':
        boxes.boxes[1].track_id = 18
    else:
        info.k[0] = 0.
    with pytest.raises(ValueError):
        localize(boxes, depth, info, LIMITS)


def test_exact_join_out_of_order_bounded_and_reset():
    join = ExactFrames(('tracks', 'depth', 'info'), capacity=2)
    boxes, depth, info = inputs()
    assert join.add('info', info) is None
    assert join.add('depth', depth) is None
    assert join.add('tracks', boxes) == (boxes, depth, info)
    assert join.add('tracks', boxes) is None
    for i in range(4):
        frame = inputs()[2]
        frame.header.stamp.nanosec += i+1
        assert join.add('info', frame) is None
    assert len(join.queues['info']) == 2
    assert join.add('info', info) is None
    assert join.add('tracks', boxes) is None
    assert join.add('depth', depth) == (boxes, depth, info)
