from unittest.mock import Mock

import numpy as np
from sensor_msgs.msg import Image

from px4_camera.detector import box_array
from px4_camera.tracking import Tracking


def test_async_result_keeps_exposure_time_and_ids():
    model = Tracking('unused', 'cpu', .5)
    frame = np.zeros((60, 80, 3), np.uint8)
    model.frame = frame.copy()
    model.worker, model.pipe = Mock(), Mock()
    raw = [('car', .92, (10, 10, 50, 40))]
    model.pipe.poll.side_effect = [True, True, False]
    model.pipe.recv.side_effect = [('ready', 'CPU'), (1., 'CPU', raw)]
    first = Image().header
    first.stamp.nanosec = 123
    model.process(frame, 1., first)
    assert model.completed is None
    model.process(frame, 1.1, Image().header)
    header, detections, tracks = model.completed
    assert header.stamp.nanosec == 123
    assert box_array(header, frame.shape, detections).boxes[0].track_id == 0
    msg = box_array(header, frame.shape, tracks)
    assert msg.boxes[0].track_id == 1 and msg.boxes[0].label == 'car'
    assert model.process(frame, 1.2, Image().header)
    assert model.completed is None  # prediction for display only


def test_worker_drains_once_without_resubmitting_duplicate_stamp():
    model = Tracking('unused', 'cpu', .5)
    frame = np.zeros((60, 80, 3), np.uint8)
    model.frame = frame.copy()
    model.worker, model.pipe = Mock(), Mock()
    model.pipe.poll.side_effect = [True, True, False]
    model.pipe.recv.side_effect = [('ready', 'GPU'), (1., 'GPU', [])]
    first = Image().header
    model.process(frame, 1., first)
    model.collect(1.)
    assert model.completed == (first, [], [])
    model.process(frame, 1., first)
    assert model.completed is None
    model.pipe.send.assert_called_once_with(1.)


def test_slow_measurement_cannot_mutate_tracks():
    model = Tracking('unused', 'cpu', .5)
    model.pipe = Mock()
    model.pipe.recv.return_value = (1., 'CPU', [])
    model.pending_header = Image().header
    model.tracker = Mock()
    model.collect(1.4)
    assert model.completed is None and not model.busy
    model.tracker.update.assert_not_called()
