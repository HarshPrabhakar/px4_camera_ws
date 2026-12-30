from unittest.mock import Mock

import numpy as np
import pytest

from px4_camera.hold_follow import Pilot
from px4_camera.road_lock import Match, select, guidance
from px4_camera.sitl_follow import OFFBOARD, POSITION


def test_depth_and_lock_identity():
    depth = np.full((480, 848), 8., dtype='f')
    targets = {'road_demo_car_1': (10, np.array([10., 0., 0.]), np.zeros(2))}
    detections = [('car', .91, (520, 390, 760, 570), 4)]

    def match(lock=None):
        return select(detections, (1280, 960), depth, np.zeros(3), np.eye(3), targets, lock)

    assert match().key == (4, 10)
    assert match().distance == pytest.approx(8.016)
    assert match((4, 11)) is None
    assert match((5, 10)) is None
    targets['road_demo_car_2'] = targets['road_demo_car_1']
    assert match() is None
    targets.pop('road_demo_car_2')
    depth[:] = np.inf
    assert match() is None


def observation(t, key=(1, 10)):
    match = Match(key, (), (), 8, np.array([10., 1., .5]), np.zeros(2))
    return t, match, np.array([0., 0., 2.4]), np.eye(3)


def control():
    px = Mock(mode=POSITION, armed=True, last=0., requested=False)
    return Pilot(px, None)


def test_require_ai_before_fresh_press():
    p = control()
    p.step(0, False, True)
    p.step(.1, True, True)
    p.observation = observation(.2)
    p.step(.2, True, True)
    p.px.setpoint.assert_not_called()
    p.step(.3, True, False)
    p.px.mode = 5
    p.step(.4, True, True)
    p.px.setpoint.assert_not_called()


@pytest.mark.parametrize('reason', ['release', 'off', 'lost', 'changed', 'stale', 'mode'])
def test_held_flight_and_interrupt(reason):
    p = control()
    p.step(0, True, False)
    for t in (.1, 1.5):
        p.observation = observation(t)
        p.step(t, True, True)
    p.px.mode_request.assert_called_once_with('offboard')
    p.px.mode = OFFBOARD
    p.step(1.6, True, True)
    assert p.state == 'FOLLOW'
    if reason == 'lost':
        p.observation = None
    if reason == 'changed':
        p.observation = observation(1.7, (2, 10))
    if reason == 'mode':
        p.px.mode = POSITION
    calls = p.px.setpoint.call_count
    p.step(2 if reason == 'stale' else 1.7, reason != 'off', reason != 'release')
    assert p.lock is None
    assert p.px.setpoint.call_count == calls
    p.px.relinquish.assert_called_once_with('posctl')


def test_guidance_standoff():
    _, match, pos, rot = observation(0)
    speed, yaw, climb = guidance(match, pos, rot, pos[2])
    assert speed[0] > 0 and yaw > 0 and climb == 0
    match.distance = 4.
    assert guidance(match, pos, rot, pos[2]) is None
