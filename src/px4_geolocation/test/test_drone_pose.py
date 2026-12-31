from types import SimpleNamespace as Msg

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from px4_geolocation.drone_pose import History, State, attitude, enu, SECOND
from px4_geolocation.pose_node import message
from std_msgs.msg import Header


def test_north_and_east():
    np.testing.assert_allclose(enu(3, 5, -4), [5, 3, 4])
    north = Rotation.from_quat(attitude([1, 0, 0, 0]))
    np.testing.assert_allclose(north.apply([1, 0, 0]), [0, 1, 0], atol=1e-9)
    east = Rotation.from_quat(attitude([2**-.5, 0, 0, 2**-.5]))
    np.testing.assert_allclose(east.as_matrix(), np.eye(3), atol=1e-9)
    with pytest.raises(ValueError):
        attitude([0]*4)


def test_slerp_short_arc():
    h = History()
    a, b = Rotation.from_euler('z', [170, -170], degrees=True).as_quat()
    h.add(0, a)
    h.add(20, b)
    q, gap = h.sample(10, rotation=True)
    assert gap == 20
    np.testing.assert_allclose(Rotation.from_quat(q).apply([1, 0, 0]), [-1, 0, 0], atol=1e-8)


def test_history_bounds_and_interpolation():
    h = History(2)
    for t in (0, 10, 20, 12):
        h.add(t, t*2)
    assert h.sample(5) is None and h.sample(21) is None
    assert h.sample(15) == (30, 10)
    assert h.sample(20) == (40, 0)
    assert h.previous(25, 4) == (None, None)


@pytest.mark.parametrize('end,value,epoch', [(SECOND, 5, 0), (20, None, 0), (20, 5, 1)])
def test_reject_gaps_invalid_and_resets(end, value, epoch):
    h = History()
    h.add(0, 1)
    h.add(end, value, epoch)
    assert h.sample(10) is None


def test_clock_and_health():
    state = State()
    offset = -1_700_000_000_000_000
    sync = Msg(timestamp=1_000_000-offset, estimated_offset=offset,
               source_protocol=1, SOURCE_PROTOCOL_DDS=2)
    state.sync(sync)
    assert state.sync_time is None
    sync.source_protocol = 2
    state.sync(sync)
    assert state.sync_time == SECOND
    msg = Msg(timestamp_sample=sync.timestamp, q=[1, 0, 0, 0], quat_reset_counter=1,
              x=1, y=2, z=3, vx=4, vy=5, vz=6, xy_valid=True, z_valid=True,
              v_xy_valid=True, v_z_valid=True, xy_reset_counter=0, z_reset_counter=0,
              vxy_reset_counter=0, vz_reset_counter=0, heading_reset_counter=0,
              xy_global=True, z_global=True, ref_lat=37.1, ref_lon=-122., ref_alt=38.,
              lat=37., lon=-122., alt=30., lat_lon_valid=True, alt_valid=True)
    for key in ['motion', 'orientation', 'fix']:
        state.update(key, msg)
    assert state.at(SECOND) is None
    health = Msg(timestamp=sync.timestamp, cs_tilt_align=True, cs_yaw_align=True,
                 fs_bad_hdg=True, get_fields_and_field_types=lambda: ['fs_bad_hdg'])
    state.update('health', health)
    assert state.at(SECOND) is None
    health.fs_bad_hdg = False
    health.timestamp += 1000
    msg.timestamp_sample += 2000
    state.update('health', health)
    state.update('motion', msg)
    state.update('orientation', msg)
    sample = state.at(SECOND+1_000_000)
    np.testing.assert_allclose(sample[0], [2, 1, -3, 5, 4, -6])
    out = message(Header(), sample, False)
    assert out.reference_valid and out.reference_latitude_deg == 37.1
    assert out.global_valid and out.global_age_s == .001 and out.estimator_healthy
    sync.estimated_offset += 100_000
    state.sync(sync)
    assert not state.motion.samples


def test_truth_separate_from_px4():
    state = State()
    state.motion.add(1, np.zeros(3))
    state.orientation.add(1, [0, 0, 0, 1])
    assert state.at(1) is None
    out = message(Header(), state.at(1, True), True)
    assert out.header.frame_id == 'baylands_enu'
    assert not out.global_valid and not out.velocity_valid and np.isnan(out.latitude_deg)
