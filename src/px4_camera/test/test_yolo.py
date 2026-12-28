import numpy as np
from sensor_msgs.msg import Image

from px4_camera.detector import bgr_image
from px4_camera.yolo import GRID, decode


def test_rgb_with_row_padding():
    msg = Image(width=1, height=2, step=4, encoding='rgb8')
    msg.data.frombytes(bytes([1, 2, 3, 0, 4, 5, 6, 0]))
    assert bgr_image(msg).tolist() == [[[3, 2, 1]], [[6, 5, 4]]]


def test_classes_scaling_and_duplicate_suppression():
    rows = np.zeros((len(GRID), 85), np.float32)
    assert not list(decode(rows, .5, 1280, 960, .35))
    # Same box for a person, car, truck, bicycle and weak person prediction.
    for i, label in enumerate([0, 2, 7, 1, 0]):
        rows[i, :2] = [5 - i, 5]
        rows[i, 4] = .8 if i != 4 else .3
        rows[i, 5 + label] = .8 if label != 7 else .7
    results = list(decode(rows, .5, 1280, 960, .35))
    assert [r[0] for r in results] == ['person', 'car']
    assert results[0][2] == (72, 72, 88, 88)
    assert np.isclose(results[0][1], .64)


def test_rolling_fps():
    from px4_camera.detector import FrameRate
    rate = FrameRate()
    assert rate.update(1.0) == 0
    assert rate.update(1.25) == 4
    for timestamp in (1.5, 1.75, 2.0, 2.25, 2.5):
        assert rate.update(timestamp) == 4
    assert rate.update(6.0) == 0


def test_gpu_pixel_order_and_grid():
    from px4_camera.gpu import focus
    from px4_camera.yolo import prediction_grid
    image = np.arange(12, dtype=np.uint8).reshape(2, 2, 3)
    assert focus(image).ravel().tolist() == [0, 1, 2, 6, 7, 8, 3, 4, 5, 9, 10, 11]
    assert prediction_grid(1280, 960).shape == (25200, 3)


def test_fallback_without_gpu(tmp_path, monkeypatch):
    from px4_camera.yolo import Yolo
    import cv2
    import pytest
    monkeypatch.setattr(cv2.dnn, 'readNetFromONNX', lambda path: object())
    path = str(tmp_path / 'missing.onnx')
    assert Yolo(path).backend == 'CPU'
    with pytest.raises(SystemExit, match='GPU unavailable'):
        Yolo(path, 'gpu')
