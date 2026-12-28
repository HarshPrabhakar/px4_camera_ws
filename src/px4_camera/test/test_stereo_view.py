import numpy as np
from px4_camera.stereo_view import Frames, Image, VIEWS, color_depth, decode


def test_latest_complete_set_only():
    frames = Frames()
    for i in (1, 2, 3):
        msg = Image()
        msg.header.stamp.sec = i
        for key in VIEWS if i < 3 else VIEWS[:-1]:
            frames.receive(key, msg)
    assert {m.header.stamp.sec for m in frames.take().values()} == {2}
    assert frames.take() is None
    frames.receive('right', msg)
    assert frames.take()['left'].header.stamp.sec == 3
    assert frames.take() is None


def test_depth_clipping_and_fixed_scale():
    values = np.array([[np.nan, -np.inf, np.inf, 0, .29, 21, .3, 3, 20]], np.float32)
    colors = color_depth(values)
    assert not colors[0, :6].any()
    assert colors[0, 6, 2] > colors[0, 6, 0]
    assert colors[0, 8, 0] > colors[0, 8, 2]
    assert np.array_equal(colors[:, 7:8], color_depth(values[:, 7:8]))


def test_padded_rgb_rows():
    msg = Image(width=1, height=2, step=4, pixel_format_type='RGB_INT8',
                data=bytes([1, 2, 3, 0, 4, 5, 6, 0]))
    assert decode('rgb', msg).tolist() == [[[3, 2, 1]], [[6, 5, 4]]]
