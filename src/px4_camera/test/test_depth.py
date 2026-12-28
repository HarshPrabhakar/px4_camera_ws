import struct

import pytest
from gz.msgs10.image_pb2 import Image

from px4_camera.depth import SOURCE, depth_message


def frame():
    raw = Image(width=2, height=2, step=12, pixel_format_type='R_FLOAT32')
    raw.header.data.add(key='frame_id', value=[SOURCE])
    raw.header.stamp.sec = 123
    raw.header.stamp.nsec = 456
    raw.data = struct.pack('<ff4xff4x', 1.25, float('inf'), float('nan'), 3.5)
    return raw


def test_depth_preserves_float_bytes_padding_and_stamp():
    raw = frame()
    msg = depth_message(raw)
    assert msg.encoding == '32FC1' and msg.is_bigendian == 0
    assert (msg.width, msg.height, msg.step) == (2, 2, 12)
    assert msg.header.frame_id == 'x500_d435_depth_optical'
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (123, 456)
    assert bytes(msg.data) == raw.data


def test_reject_other_drone():
    raw = frame()
    raw.header.data[0].value[0] = 'x500_d435_1::d435_link::d435_depth'
    with pytest.raises(ValueError, match='Expected'):
        depth_message(raw)


@pytest.mark.parametrize('field,value', [('step', 4), ('data', b''), ('pixel_format_type', Image(pixel_format_type='L_INT8').pixel_format_type)])
def test_reject_malformed_depth(field, value):
    raw = frame()
    setattr(raw, field, value)
    with pytest.raises(ValueError):
        depth_message(raw)
