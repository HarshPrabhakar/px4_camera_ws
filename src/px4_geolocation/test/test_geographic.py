"""Exercise ordering, datum, validity and simulated geographic message semantics."""
from math import isnan

import numpy as np
import pytest
from geometry_msgs.msg import Point
from px4_camera_interfaces.msg import WorldObject, WorldObjectArray
from px4_geolocation.geographic import Geographic
from px4_geolocation.geographic_node import display
from px4_geolocation.world_geometry import baylands_origin

ORIGIN = (37.412173071650805, -121.998878727967, 38.)


@pytest.fixture(scope='module')
def geo():
    return Geographic(ORIGIN)


@pytest.mark.parametrize('xyz', [(0, 0, 0), (0, 0, -3), (100, 80, 9),
                                 (-850, 670, 120), (5, -76, -.5)])
def test_roundtrip(geo, xyz):
    np.testing.assert_allclose(geo.to_enu(*geo.to_geographic(*xyz)), xyz, atol=1e-6, rtol=0)


def test_axis_order_and_height(geo):
    np.testing.assert_allclose(geo.to_geographic(0, 0, 0), ORIGIN, atol=1e-8, rtol=0)
    assert geo.to_geographic(1, 0, 0)[1] > ORIGIN[1]
    assert geo.to_geographic(0, 1, 0)[0] > ORIGIN[0]
    assert geo.to_geographic(0, 0, 5)[2] == pytest.approx(43., abs=1e-7)
    # Independent Gazebo Math 7 LOCAL2 result.
    np.testing.assert_allclose(geo.to_geographic(100, 80, 9),
                               [37.41289387652284, -121.99774915091795, 47.00128617230803],
                               atol=1e-8, rtol=0)


def test_metadata_and_invalid_points(geo):
    frame = WorldObjectArray(enabled=True)
    frame.header.frame_id = 'baylands_enu'
    frame.header.stamp.sec = 25
    for track, valid, x in [(2, True, 11.), (3, False, 1.), (4, True, float('nan')), (0, True, 2.)]:
        item = WorldObject(valid=valid, position=Point(x=x))
        item.camera.box.track_id = track
        item.camera.box.label = 'car'
        item.camera.box.confidence = .75
        frame.objects.append(item)
    result = geo.convert(frame)
    assert result.simulated and result.header == frame.header and result.enabled
    assert [o.track_id for o in result.objects] == [2, 3, 4, 0]
    first = result.objects[0]
    assert first.valid and first.label == 'car' and first.confidence == .75
    assert 'lat=37.41 ' in display(first, 2)
    assert first.latitude_deg != 37.41
    for obj in result.objects[1:]:
        assert not obj.valid and all(map(isnan, (obj.latitude_deg, obj.longitude_deg,
                                                 obj.altitude_ellipsoid_m)))
    frame.enabled = False
    assert not geo.convert(frame).objects
    frame.header.frame_id = 'px4_local_enu'
    with pytest.raises(ValueError):
        geo.convert(frame)


@pytest.mark.parametrize('heading,axes', [('45', 'ENU'), ('0', 'NED'), ('0', 'ENU')])
def test_world_configuration(tmp_path, heading, axes):
    world = tmp_path/'Tools/simulation/gz/worlds/baylands.sdf'
    world.parent.mkdir(parents=True)
    world.write_text(f"""<sdf><world><spherical_coordinates>
        <surface_model>EARTH_WGS84</surface_model><world_frame_orientation>{axes}</world_frame_orientation>
        <latitude_deg>37</latitude_deg><longitude_deg>-122</longitude_deg>
        <heading_deg>{heading}</heading_deg><elevation>38</elevation>
        </spherical_coordinates></world></sdf>""")
    if heading == '0' and axes == 'ENU':
        assert baylands_origin(tmp_path) == (37., -122., 38.)
    else:
        with pytest.raises(ValueError):
            baylands_origin(tmp_path)
