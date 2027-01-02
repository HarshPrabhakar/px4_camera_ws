import math

import numpy as np
import pytest
from px4_camera_interfaces.msg import FilteredObject as F, WorldObjectArray, WorldObject
from px4_geolocation.position_filter import FilterBank, Config


def frame(ms, *items, enabled=True):
    m = WorldObjectArray(enabled=enabled)
    m.header.frame_id = 'baylands_enu'
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(ms*1_000_000, 10**9)
    for i, value in items:
        obj = WorldObject(valid=value is not None)
        obj.camera.box.track_id = i
        obj.camera.box.label = 'car'
        if value is not None:
            obj.position.x, obj.position.y, obj.position.z = map(float, value)
        m.objects.append(obj)
    return m


def test_irregular_motion_and_independent_ids():
    bank = FilterBank()
    for ms in (100, 130, 200, 350, 410, 490, 610, 715, 800, 900, 1085):
        t = ms/1000
        msg = frame(ms, (3, [2*t, 0, t]), (8, [0, -3*t, 0]))
        result = bank.update(msg)
        assert result.header == msg.header and len(result.objects) == 2
    a, b = result.objects
    assert a.track_id == 3 and b.track_id == 8
    assert a.state == b.state == F.MEASURED
    assert a.velocity_valid and a.heading_valid
    np.testing.assert_allclose([a.velocity.x, a.velocity.y, a.velocity.z, a.speed_mps],
                               [2, 0, 1, math.sqrt(5)], atol=.01)
    assert a.heading_deg == pytest.approx(90) and b.heading_deg == pytest.approx(180)


def test_covariance_warmup_and_heading():
    bank = FilterBank()
    first = bank.update(frame(100, (1, [0, 0, 0]))).objects[0]
    assert not first.velocity_valid and math.isnan(first.speed_mps)
    for t in range(200, 1500, 100):
        obj = bank.update(frame(t, (1, [0, 0, 0]))).objects[0]
    assert obj.velocity_valid and not obj.heading_valid and math.isnan(obj.heading_deg)
    eig = np.linalg.eigvalsh(obj.position_covariance.reshape(3, 3))
    assert 0 < min(eig) <= max(eig) < first.position_covariance[0]


def test_outlier_missing_and_expiry():
    bank = FilterBank()
    for t in range(100, 1001, 100):
        base = bank.update(frame(t, (4, [0, 0, 0]))).objects[0]
    spike = bank.update(frame(1100, (4, [2, 0, 0]))).objects[0]
    assert spike.state == F.PREDICTED and spike.outlier_rejected and spike.position.x == 0
    assert spike.position_covariance[0] > base.position_covariance[0]
    assert bank.update(frame(1200, (4, None))).objects[0].measurement_age_ms == 200
    assert bank.update(frame(1300, (4, [np.nan, 0, 0]))).objects[0].state == F.PREDICTED
    assert bank.update(frame(1600)).objects[0].state == F.PREDICTED
    lost = bank.update(frame(1601)).objects[0]
    assert lost.state == F.LOST and not lost.velocity_valid and math.isnan(lost.position.x)
    assert np.isnan(lost.position_covariance).all() and not bank.tracks
    assert not bank.update(frame(1700)).objects


def test_gap_recovery_and_cold_restart():
    bank = FilterBank()
    for t in range(100, 701, 100):
        bank.update(frame(t, (1, [t*.002, 0, 0])))
    obj = bank.update(frame(900)).objects[0]
    assert obj.position.x == pytest.approx(1.8, abs=.01) and obj.state == F.PREDICTED
    obj = bank.update(frame(1000, (1, [2, 0, 0]))).objects[0]
    assert obj.state == F.MEASURED and obj.measurement_age_ms == 0
    obj = bank.update(frame(1900, (1, [-30, 0, 0]))).objects[0]
    assert obj.position.x == -30 and not obj.velocity_valid


def test_switch_rewind_and_invalid_identity():
    b = FilterBank()
    assert not b.update(frame(100, (0, [1, 2, 3]), (2, None))).objects
    b.update(frame(200, (1, [0, 0, 0])))
    assert b.update(frame(200)) is None
    msg = frame(300, (1, [30, 1, 0]))
    msg.objects[0].camera.box.label = 'person'
    assert b.update(msg).objects[0].position.x == 30
    assert b.update(frame(400, (1, None), (1, None))).objects[0].state == F.LOST
    assert not b.tracks
    b.update(frame(500, (4, [0, 0, 0])))
    assert not b.update(frame(100)).objects
    b.update(frame(200, (4, [0, 0, 0])))
    assert not b.update(frame(300, enabled=False)).objects and not b.tracks


def test_silent_stream_watchdog():
    b = FilterBank()
    b.update(frame(100, (1, [0, 0, 0])))
    msg = b.timeout()
    assert msg.stream_stale and msg.objects[0].state == F.LOST
    assert b.timeout() is None and not b.tracks


@pytest.mark.parametrize('name', ['max_age', 'measurement_std', 'gate', 'process_noise'])
def test_invalid_config(name):
    with pytest.raises(ValueError):
        Config(**{name: 0.})


def test_frame_validation():
    b = FilterBank()
    with pytest.raises(ValueError):
        b.update(frame(0))
    m = frame(100)
    m.header.frame_id = 'x500_front_optical'
    with pytest.raises(ValueError):
        b.update(m)


def test_deterministic_noise_and_response():
    rng = np.random.default_rng(13)
    b = FilterBank()
    raw, estimates = [], []
    for t in range(50, 15001, 50):
        sample = rng.normal(0, .045, 3)
        raw.append(sample)
        p = b.update(frame(t, (1, sample))).objects[0].position
        estimates.append([p.x, p.y, p.z])
    assert np.std(estimates) < .85*np.std(raw)
    b = FilterBank()
    for i in range(-20, 61):
        x = max(0., i*.05)
        result = b.update(frame(50*(i+21), (1, [x, 0., 0.]))).objects[0]
        assert abs(x-result.position.x) < .1
        if i >= 6:
            assert abs(result.speed_mps-1) < .15
