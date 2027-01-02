import numpy as np
import pytest
from std_msgs.msg import Header
from visualization_msgs.msg import Marker
from px4_camera_interfaces.msg import (
    DronePose, FilteredObject, FilteredObjectArray, GeographicObject, GeographicObjectArray)
from px4_geolocation.camera_geometry import Camera
from px4_geolocation.geo_panel import rows
from px4_geolocation.markers import Layer, Tracks, airframe, references, xyz
from px4_geolocation.world_geometry import LOCAL, WORLD


def frame():
    f = FilteredObjectArray(header=Header(frame_id=WORLD), enabled=True)
    f.header.stamp.sec = 1
    o = FilteredObject(label='car', track_id=1, state=FilteredObject.MEASURED)
    o.position_covariance = np.diag([.01, .04, .09]).flatten()
    o.velocity_valid = True
    o.velocity.y = 2.
    f.objects.append(o)
    return f


def test_camera_geometry_after_yaw():
    msg = DronePose(header=Header(frame_id=LOCAL), estimator_healthy=True, reference_valid=True)
    msg.header.stamp.sec = 1
    msg.pose.orientation.z = msg.pose.orientation.w = .5**.5
    msg.pose.position.z = 4.
    cam = Camera(1280, 960, np.pi/2, .1, 50., (0., 0., 0.))
    items = airframe(msg, (0., 0., 0.), [.1, 0., 0.], cam)
    optical = [m for m in items if m.ns == 'Camera optical']
    np.testing.assert_allclose(xyz(optical[2].points[1]), [0, .58, 4], atol=1e-8)
    edges = items[-1].points
    assert len(edges) == 16
    np.testing.assert_allclose(xyz(edges[1]), [-3., 3.1, 6.25])
    msg.estimator_healthy = False
    with pytest.raises(ValueError):
        airframe(msg, (0., 0., 0.), [.1, 0., 0.], cam)


def test_covariance_velocity_and_removal():
    tracks, layer, f = Tracks(), Layer(), frame()
    items, _ = tracks.render(f)
    layer.update(f.header, items)
    assert all(m.lifetime.sec == 2 for m in items)
    markers = {m.ns: m for m in items}
    np.testing.assert_allclose(xyz(markers['Uncertainty'].scale), [.4, .8, 1.2])
    assert markers['Velocity 1s'].points[1].y == 2.
    f.objects[0].velocity_valid = False
    updated = layer.update(f.header, tracks.render(f)[0]).markers
    assert [m.ns for m in updated if m.action == Marker.DELETE] == ['Velocity 1s']
    f.objects[0].state = FilteredObject.LOST
    deletes = layer.update(f.header, tracks.render(f)[0]).markers
    assert deletes and all(m.action == Marker.DELETE for m in deletes)


@pytest.mark.parametrize('reason', ['rewind', 'off', 'timeout', 'gap'])
def test_prediction_and_trail_reset(reason):
    tracks, f = Tracks(), frame()
    tracks.render(f)
    f.header.stamp.nanosec = 100000000
    f.objects[0].position.x = 1.
    tracks.render(f)
    f.header.stamp.nanosec = 200000000
    f.objects[0].state = FilteredObject.PREDICTED
    items, trail = tracks.render(f)
    assert len(trail[0].points) == 2
    assert any(m.text.endswith('~') for m in items)
    f.enabled = reason != 'off'
    f.stream_stale = reason == 'timeout'
    f.header.stamp.sec = 0 if reason == 'rewind' else 2
    assert tracks.render(f)[1] == []
    assert not any(tracks.history.values())


def test_large_track_ids_do_not_collide():
    f = frame()
    f.objects.append(FilteredObject(label='person', track_id=2**63+1, state=1))
    items, _ = Tracks().render(f)
    assert len({(m.ns, m.id) for m in items}) == len(items)


def test_reference_error_is_raw_and_invalid_has_no_endpoint():
    row = dict(entity='car', track_id=4, truth_x=1., truth_y=2., truth_z=3., valid=False)
    assert references(Header(), [row])[-1].text == 'invalid'
    row.update(valid=True, dx_m=.3, dy_m=.4, dz_m=0., error3d_m=.5)
    items = references(Header(), [row])
    np.testing.assert_allclose(xyz(items[1].points[1]), [1.3, 2.4, 3.])
    assert items[-1].text == '50.0 cm'


def test_geographic_table_requires_matching_exposure_and_id():
    f = frame()
    geo = GeographicObjectArray(header=Header(frame_id=WORLD), simulated=True, enabled=True,
                                objects=[GeographicObject(track_id=1, valid=True, latitude_deg=37.)])
    assert next(rows(f, geo))[0][-3] == '—'
    geo.header.stamp.sec = 1
    assert next(rows(f, geo))[0][-3] == '37.0000000'
    geo.objects[0].track_id = 2
    assert next(rows(f, geo))[0][-3] == '—'
