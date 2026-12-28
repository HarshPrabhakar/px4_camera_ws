import math

import numpy as np
import pytest

from px4_camera.follow_math import (DEPTH_ORIGIN, clear, depth_range, guidance,
                                    motion, obstruction, spawn_point)


def test_wasd_and_forward():
    pos = np.zeros(2)
    point, yaw, vel = motion(pos, 0., {'w'}, 1)
    assert np.allclose(point, [1, 0]) and np.allclose(vel, point)
    assert np.allclose(motion(point, yaw, {'s'}, 1)[0], pos)
    assert motion(pos, yaw, {'a'}, 1)[1] > 0
    assert motion(pos, yaw, {'d'}, 1)[1] < 0
    assert np.allclose(motion(point, yaw, set(), 1)[0], point)


def test_spacing_and_yaw():
    def follow(x, y, blocked=False, obstacles=()):
        return guidance(np.zeros(2), 0., np.array([x, y]), np.zeros(2), obstacles, blocked)
    assert np.allclose(follow(8, 0)[0], 0)
    assert 0 < follow(14, 0)[0][0] <= 1.65
    assert follow(6, 0)[0][0] < 0
    assert follow(0, 8)[1] > 0
    assert follow(0, 8)[2] == 'Turning'
    assert follow(10, 0, True)[2] == 'Depth brake'
    assert follow(10, 0, False, [(np.array([3., 0]), 1)])[2] == 'Field brake'


def test_measured_depth_and_obstacle():
    depth = np.full((480, 848), np.inf, np.float32)
    target = DEPTH_ORIGIN + [8., 0, 0]
    assert depth_range(depth, target, np.zeros(3), np.eye(3), .45) is None
    depth[225:255, 410:438] = 7.88
    assert depth_range(depth, target, np.zeros(3), np.eye(3), .45) == pytest.approx(7.88)
    assert not obstruction(depth)
    depth[225:255, 410:438] = 2.2
    assert obstruction(depth)
    assert depth_range(depth, target, np.zeros(3), np.eye(3), .45) is None


def test_choose_clear_spawn_and_guard_bounds():
    obstacles = [(np.array([8., 0]), 2.6)]
    point, yaw = spawn_point(np.zeros(2), 0., obstacles, 2.5)
    assert math.isclose(np.linalg.norm(point), 8)
    assert yaw != 0 and clear(point, obstacles, 2.5)
    assert not clear(np.array([34., 0]), [], .45)
