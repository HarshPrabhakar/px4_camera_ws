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
