"""Controlled detection gaps and competing person hypotheses."""
from unittest.mock import Mock

import numpy as np
import pytest
from sensor_msgs.msg import Image

from px4_camera.recovery import RecoveryTracker
from px4_camera.tracking import Tracking


RED = (30, 40, 190)
BLUE = (180, 70, 30)


def observe(model, now, *people, score=.95):
    pixels = np.zeros((180, 480, 3), np.uint8)
    boxes = []
    for x, color in people:
        pixels[30:150, x:x+40] = color
        boxes.append(('person', score, (x, 30, x+40, 150)))
    model.update(boxes, now, pixels)
    return {r[-1]: r[2][0] for r in model.visible(now, 480, 180)}


def prepare(seconds=2.5):
    model = RecoveryTracker(seconds=seconds)
    model.next_id = 1024
    for t in (.6, .7, .8, .9, 1.):
        assert observe(model, t, (100, RED)) == {1024: 100}
    assert not observe(model, 1.1)
    return model


@pytest.mark.parametrize('gap', [.5, 1., 1.1, 2., 2.5])
def test_return_at_same_location(gap):
    model = prepare()
    assert observe(model, 1.+gap, (100, RED)) == {1024: 100}
    assert model.recovered == {1024}


def test_expiry_and_configurable_window():
    for memory, gap in ((2.5, 3.), (1., 1.1)):
        model = prepare(memory)
        assert not observe(model, 1.+gap, (100, RED))
        assert 1025 in observe(model, 1.1+gap, (100, RED))


def test_reject_different_appearance_and_implausible_jump():
    for person in ((100, BLUE), (350, RED)):
        model = prepare()
        assert not observe(model, 2., person)
        assert set(observe(model, 2.1, person)) == {1025}


def test_lost_track_requires_strong_measurement_and_valid_crop():
    model = prepare()
    assert not observe(model, 1.3, (100, RED), score=.25)
    model.update([('person', .95, (100, 30, 140, 150))], 1.6, None)
    assert not model.visible(1.6, 480, 180)


def test_one_lost_two_equal_candidates():
    model = prepare()
    assert not observe(model, 2., (80, RED), (120, RED))
    assert model.ambiguous == {1024}
    assert not model.recovered


@pytest.mark.parametrize('other', [RED, BLUE])
def test_crossing_and_merged_detection(other):
    model = RecoveryTracker()
    for i in range(13):
        people = [(30+i*10, RED), (150-i*10, other)]
        seen = observe(model, i/10, *sorted(people[:1] if i == 6 else people))
        if i == 6 and other == RED:
            assert model.ambiguous == {1, 2} and not seen
        if i < 6 or i > 7:
            assert seen[1] == pytest.approx(30+i*10, abs=2)
            assert seen[2] == pytest.approx(150-i*10, abs=2)


def test_rewind_does_not_link_across_sessions():
    model = prepare()
    assert set(observe(model, .01, (100, RED))) == {1025}
    assert not model.recovered


def test_ai_off_on_invalidates_memory_and_drains_old_worker():
    tracking = Tracking('unused', 'cpu', .5, person_memory=2.5)
    tracking.tracker = prepare()
    tracking.frame = np.full((180, 480, 3), RED, np.uint8)
    tracking.worker, tracking.pipe = Mock(), Mock()
    box = [('person', .95, (100, 30, 140, 150))]
    tracking.pipe.recv.side_effect = [(1., 'GPU', box), (2., 'GPU', box)]
    tracking.pause()
    assert not tracking.tracker.tracks
    tracking.process(tracking.frame.copy(), 2., Image().header)
    assert tracking.completed is None
    tracking.collect(2.)
    assert tracking.completed[2][0][-1] == 1025


def test_inactive_memory_cap():
    model = RecoveryTracker()
    boxes = [('person', .9, (10*i, 0, 10*i+8, 24)) for i in range(50)]
    model.update(boxes, 0., np.zeros((40, 510, 3), np.uint8))
    assert len(model.tracks) == 50
    model.update([], .1)
    assert len(model.tracks) == 32
