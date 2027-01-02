"""Check evaluation math independently of detector and simulator state."""
from types import SimpleNamespace as Record

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Point
from px4_camera_interfaces.msg import WorldObject, WorldObjectArray

from px4_geolocation.accuracy_report import identity_changes, stats
from px4_geolocation.validation import (RIG, Reference, assign, closest, first_surface,
                                        spatial_errors)


def test_nearest_timestamp_and_cutoff():
    history = {10_000_000: 'early', 20_000_000: 'late'}
    assert closest(history, 18_000_000, 3_000_000) == ('late', 2.)
    assert closest(history, 25_000_000, 3_000_000) == (None, None)
    assert closest({}, 0, 0) == (None, None)


def test_axes_and_euclidean_errors():
    errors = spatial_errors(np.array([4, -2, 15]), np.array([1, 2, 3]))
    assert errors == dict(dx_m=3, dy_m=-4, dz_m=12, horizontal_m=5, error3d_m=13)


def test_absolute_error_statistics():
    np.testing.assert_allclose(stats([-4, 3, 0]), [3, 7/3, np.sqrt(25/3), 3, 3.9, 4])


def test_nearest_visible_and_duplicate_rejection():
    models = {'far': 10., 'near': 4.}
    mesh = Record(hit=lambda m, o, ray: m)
    assert first_surface(models, dict.fromkeys(models, mesh), None, None) == ('near', 4.)
    assert first_surface({}, {'car': mesh}, None, None) == (None, None)
    assert assign([('a', 1.), ('b', 2.), ('a', 3.)]) == [(None, None), ('b', 2.), (None, None)]


def test_identity_counts():
    rows = [{'entity': name, 'track_id': i} for name, i in
            [('person', 1), ('suv', 2), ('person', 1), ('', 4), ('person', 5), ('suv', 6)]]
    assert identity_changes(rows) == 2


@pytest.fixture
def observation():
    camera = Record(width=100, height=100, focal=50.)
    # Sensor is 1 m forward. A front plane is another 4 m away.
    mesh = Record(hit=lambda model, start, ray: (model[0][0]-start[0])/ray[0])
    ref = Reference((37., -122., 38.), {'rgb': camera, 'depth': camera}, {'person': mesh})
    obj = WorldObject(valid=True, position=Point(x=5., y=0., z=0.))
    obj.camera.box.label = 'person'
    obj.camera.box.track_id = 1
    obj.camera.box.right = obj.camera.box.bottom = 100
    obj.camera.position.z = 4.
    world = WorldObjectArray(objects=[obj], enabled=True)
    models = {k: (np.array([x, 0., 0.]), Rotation.identity())
              for k, x in [(RIG, 0), ('base_link', 0), ('camera_link', 1), ('person', 5)]}

    def score(t):
        return next(ref.evaluate(world, None, None, models, None, t, 'test', 0., None))
    return obj, score


def test_estimate_never_selects_truth(observation):
    obj, score = observation
    assert score(1)['error3d_m'] == 0
    obj.position.x = 500.
    result = score(2)
    assert result['truth_x'] == 5 and result['error3d_m'] == 495


def test_invalid_depth_not_scored(observation):
    obj, score = observation
    obj.valid = False
    row = score(1)
    assert row['entity'] == 'person' and not row['valid'] and 'error3d_m' not in row


def test_label_mismatch_unmatched(observation):
    obj, score = observation
    obj.camera.box.label = 'car'
    assert 'entity' not in score(1)


def test_switch_and_reacquisition(observation):
    obj, score = observation
    assert score(1)['id_switch'] == 0
    obj.camera.box.track_id = 2
    assert score(100_000_001)['id_switch'] == 1
    obj.camera.box.track_id = 3
    assert score(2_000_000_001)['id_switch'] == 0
