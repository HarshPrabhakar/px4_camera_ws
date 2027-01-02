"""Exact exposure, identity, calibration and freshness checks without a live graph."""
from copy import deepcopy
import os
from pathlib import Path

import numpy as np
import pytest
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from px4_camera_interfaces.msg import CameraBox, CameraBoxArray, DronePose
from px4_geolocation.object_localization import localize
from px4_geolocation.perception import Perception, RGB, LOCAL
from px4_geolocation.position_filter import FilterBank
from px4_geolocation.world_node import WorldFrames


@pytest.fixture
def state():
    root = Path(__file__).resolve().parents[3]
    return Perception(Path(os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot')),
                      root/'models/x500_mono_cam_d435/model.sdf')


def inputs(state, sec=1, labels=('person', 'truck')):
    info = state.info
    info.header.stamp.sec = sec
    tracks = CameraBoxArray(header=deepcopy(info.header), enabled=True, width=info.width, height=info.height)
    for i, label in enumerate(labels):
        x = info.width//2 + i*100
        tracks.boxes.append(CameraBox(track_id=1024+i, label=label, confidence=.95,
                                      left=x-20, right=x+20, top=430, bottom=530))
    depth = Image(header=deepcopy(info.header), encoding='32FC1', width=info.width,
                  height=info.height, step=info.width*4)
    depth.data.frombytes(np.full((info.height, info.width), 5., dtype='<f4').tobytes())
    camera = localize(tracks, depth, info, state.limits)
    pose = DronePose(header=Header(frame_id=LOCAL), estimator_healthy=True, reference_valid=True)
    pose.header.stamp.sec = sec
    pose.pose.orientation.w = 1.
    (pose.reference_latitude_deg, pose.reference_longitude_deg,
     pose.reference_altitude_amsl_m) = state.origin
    frames = WorldFrames(state.origin, state.mount)
    frames.add('pose', pose)
    world = frames.add('camera', camera)
    return dict(depth=depth, camera=camera, tracks=tracks, pose=pose, world=world,
                filter=FilterBank().update(world))


def feed(state, batch, now=0.):
    result = None
    for key, msg in batch.items():
        result = state.add(key, msg, now) or result
    return result


def test_order_independent_single_exposure_and_expiry(state):
    batch = inputs(state)
    batch['world'].objects.reverse()
    batch['filter'].objects.reverse()
    result = feed(state, dict(reversed(batch.items())))
    assert result.status == 'SINGLE' and result.single_candidate_id == 1024
    assert result.people[0].measurement.camera.position.z == 5.
    assert result.people[0].measurement.position.x == pytest.approx(5.12)
    assert feed(state, batch, .2) is None
    assert state.tick(.34) is None
    expired = state.tick(.36)
    assert expired.status == 'STALE' and not expired.people and not expired.single_candidate_id
    assert state.tick(.5) is None
    assert feed(state, inputs(state, 2), .6).single_candidate_id == 1024


@pytest.mark.parametrize('fault', ['depth', 'pose', 'frame', 'duplicate', 'world', 'prediction',
                                   'rejected', 'old', 'uncertain', 'wrong_id', 'camera', 'disabled',
                                   'timeout', 'nan', 'box', 'gap', 'zero'])
def test_faults_withhold_candidate(state, fault):
    batch = inputs(state)
    estimate = batch['filter'].objects[0]
    if fault == 'depth':
        np.frombuffer(batch['depth'].data, dtype='<f4').fill(np.nan)
    elif fault == 'pose':
        batch['pose'].estimator_healthy = False
    elif fault == 'frame':
        batch['pose'].header.frame_id = RGB
    elif fault == 'duplicate':
        batch['filter'].objects.append(estimate)
    elif fault == 'world':
        batch['world'].objects[0].position.y += .5
    elif fault == 'prediction':
        estimate.state = estimate.PREDICTED
    elif fault == 'rejected':
        estimate.outlier_rejected = True
    elif fault == 'old':
        estimate.measurement_age_ms = 10.
    elif fault == 'uncertain':
        estimate.position_covariance[4] = .25
    elif fault == 'wrong_id':
        estimate.track_id = 123
    elif fault == 'camera':
        batch['camera'].objects[0].position.x += 1.
    elif fault == 'disabled':
        batch['tracks'].enabled = False
    elif fault == 'timeout':
        batch['filter'].stream_stale = True
    elif fault == 'nan':
        estimate.position.x = float('nan')
    elif fault == 'box':
        batch['tracks'].boxes[0].left = 123
    elif fault == 'gap':
        batch['pose'].interpolation_gap_s = .11
    elif fault == 'zero':
        batch['tracks'].boxes[0].track_id = 0
    result = feed(state, batch)
    assert not result.people and not result.single_candidate_id


def test_multiple_or_partial_never_selects_remaining_person(state):
    batch = inputs(state, labels=('person', 'person'))
    result = feed(state, batch)
    assert result.status == 'MULTIPLE' and len(result.people) == 2 and not result.single_candidate_id
    batch = inputs(state, 2, ('person', 'person'))
    batch['filter'].objects.pop()
    result = feed(state, batch)
    assert result.status == 'INCOMPLETE' and len(result.people) == 1 and not result.single_candidate_id


def test_never_joins_nearest_stamp(state):
    batch = inputs(state)
    batch['depth'].header.stamp.nanosec = 1
    assert feed(state, batch) is None
    assert state.tick(.4).status == 'STALE'


def test_rewind_and_stale_join(state):
    assert feed(state, inputs(state, 4)).single_candidate_id
    assert feed(state, inputs(state, 1), .1).status == 'CLOCK_RESET'
    batch = inputs(state, 2)
    delayed = batch.pop('filter')
    assert feed(state, batch, .2) is None
    assert state.add('filter', delayed, .6).status == 'STALE'
    assert feed(state, inputs(state, 3), .7).single_candidate_id == 1024


def test_no_person_and_no_unbounded_history(state):
    assert feed(state, inputs(state, labels=('car',))).status == 'NO_PERSON'
    for sec in range(2, 30):
        msg = CameraBoxArray(header=Header(frame_id=RGB), enabled=True)
        msg.header.stamp.sec = sec
        state.add('tracks', msg, .15)
    assert len(state.pending['tracks']) == 12
