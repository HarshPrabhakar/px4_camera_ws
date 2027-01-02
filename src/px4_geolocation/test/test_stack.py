from pathlib import Path

import pytest
import yaml

from px4_geolocation.stack import Health, STREAMS, plan
from px4_geolocation.position_filter import Config


CONFIG = yaml.safe_load((Path(__file__).resolve().parents[3]/'config/geolocation.yaml').read_text())


def test_live_keeps_existing_defaults():
    jobs = plan(CONFIG)
    assert jobs['rgb'] == ['view.sh'] and jobs['depth'] == ['depth.sh']
    assert '--track' in jobs['detector']
    assert float(jobs['filter'][-1]) == Config().measurement_std
    assert jobs['display'] == ['rviz.sh', '--panel']
    assert not any('follow' in str(job) or 'sim.sh' in job for job in jobs.values())


def test_replay_has_no_live_inputs_or_reference():
    jobs = plan(dict(CONFIG, mode='replay', headless=True, truth=True, switch_axis=7))
    assert not {'rgb', 'depth', 'pose', 'agent'} & jobs.keys()
    assert '--switch-axis' not in jobs['detector']
    assert jobs['display'] == ['rviz.sh', '--markers-only']


def test_console_reuses_existing_nodes():
    jobs = plan(dict(CONFIG, mode='console', agent=False))
    assert not {'rgb', 'detector', 'agent'} & jobs.keys()
    assert 'pose' in jobs and 'depth' in jobs


@pytest.mark.parametrize('override', [
    dict(agent='false'), dict(sync_ms=21), dict(confidence=float('nan')),
    dict(stale_seconds=-1), dict(switch_axis=1), dict(unknown=True), dict(mode='flight')])
def test_invalid_configuration(override):
    with pytest.raises(ValueError):
        plan(dict(CONFIG, **override))


def sample(key, sec=1):
    msg = STREAMS[key][1]()
    msg.header.stamp.sec = sec
    if key == 'pose':
        msg.estimator_healthy = msg.reference_valid = True
    if hasattr(msg, 'enabled'):
        msg.enabled = True
    return msg


@pytest.mark.parametrize('key', ['rgb', 'depth', 'pose'])
def test_stalled_stream_and_recovery(key):
    health = Health(2.)
    for name in STREAMS:
        health.receive(name, sample(name), 0.)
        health.receive(name, sample(name, 1 if name == key else 2), 1.5)
    assert health.report(2.)[1] == [key]
    health.receive(key, sample(key, 3), 2.1)
    assert health.report(2.2) == ('Streaming', [])


def test_invalid_pose_and_stream_timeout():
    health = Health(2.)
    pose = sample('pose')
    pose.estimator_healthy = False
    health.receive('pose', pose, 1.)
    lost = sample('filter')
    lost.stream_stale = True
    health.receive('filter', lost, 1.)
    assert not health.seen
