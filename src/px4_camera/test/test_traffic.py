"""Baylands route checks without a running simulator."""
from math import dist, pi
from pathlib import Path

import pytest


@pytest.fixture
def traffic(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[3] / 'scripts'))
    import traffic
    return traffic


@pytest.mark.parametrize('runner,radius,extra', [(False, 1.43, 0), (True, 3.65, 8)])
def test_continuous_loop(traffic, runner, radius, extra):
    length = traffic.LENGTH + extra
    half = length + pi*radius
    for d in (0, length, half, half+length, 2*half):
        before = traffic.route(d-.001, runner)
        after = traffic.route(d+.001, runner)
        assert dist(before[:3], after[:3]) < .0021
    assert traffic.route(0, runner) == pytest.approx(traffic.route(2*half, runner))


def test_runners_move_and_cleanup_names_are_scoped(traffic):
    plan = list(traffic.traffic(0, 3, 123))
    assert plan == list(traffic.traffic(0, 3, 123))
    poses = traffic.frame(plan, 0).pose
    assert len({p.name for p in poses}) == 27
    assert all(traffic.OWNED.fullmatch(p.name) for p in poses)
    assert all(not traffic.OWNED.fullmatch(name) for name in
               ['field_car_1', 'x500_mono_cam_0', 'road_demo_car_1_backup'])
    assert traffic.OWNED.fullmatch('road_demo_car_1')
    later = traffic.frame(plan, .2).pose
    assert later[0].position != poses[0].position
    assert later[1].orientation != poses[1].orientation


def test_long_route_and_near_start(traffic):
    assert traffic.LENGTH > 350
    assert dist(traffic.route(0)[:2], traffic.route(traffic.LENGTH)[:2]) > 290
    plan = list(traffic.traffic(0, 2, 11, near=True))
    assert plan[0][2] < 10
    for runner in (False, True):
        for d in traffic.STATIONS:
            assert dist(traffic.route(d-.01, runner)[:3], traffic.route(d+.01, runner)[:3]) < .03
