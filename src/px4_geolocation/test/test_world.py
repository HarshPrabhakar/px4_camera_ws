"""Independent known-axis transforms and a moving observer of one fixed point."""
from math import sin, cos, isnan

import numpy as np
import pytest
from geometry_msgs.msg import Point
from px4_camera_interfaces.msg import CameraObject, CameraObjectArray, DronePose
from px4_geolocation.world_geometry import LOCAL, RGB, WORLD, offset
from px4_geolocation.world_node import WorldFrames

ORIGIN = (37., -122., 38.)


def inputs(t=1):
    pose = DronePose(estimator_healthy=True, reference_valid=True, reference_latitude_deg=37.,
                     reference_longitude_deg=-122., reference_altitude_amsl_m=38.)
    pose.header.frame_id = LOCAL
    pose.pose.orientation.w = 1.
    obj = CameraObject(valid=True, position=Point(x=1., y=2., z=5.))
    obj.box.track_id = 17
    frame = CameraObjectArray(enabled=True, objects=[obj])
    frame.header.frame_id = RGB
    pose.header.stamp.sec = frame.header.stamp.sec = t
    return pose, frame


def xyz(p):
    return [p.x, p.y, p.z]


def test_axes_origin_mount_and_exact_join():
    frames = WorldFrames(ORIGIN, [.12, .03, .002])
    pose, frame = inputs()
    pose.reference_altitude_amsl_m = 40.
    assert frames.add('camera', frame) is None
    output = frames.add('pose', pose)
    assert output.header.frame_id == WORLD and output.objects[0].camera.box.track_id == 17
    np.testing.assert_allclose(xyz(output.objects[0].position), [5.12, -.97, .002], atol=1e-9)
    assert frames.add('camera', frame) is None
    assert frames.add('pose', inputs(3)[0]) is None
    assert frames.add('camera', inputs(2)[1]) is None


def test_stationary_point_combined_roll_pitch_yaw_translation():
    mount = np.array([.12, .03, .002])
    frames = WorldFrames(ORIGIN, mount)
    fixed = np.array([9., 2., .7])
    for i in range(21):
        pose, frame = inputs()
        pose.header.stamp.nanosec = frame.header.stamp.nanosec = i*30_000_000
        position = np.array([.09*i, -.07*i, 1.+i*.03])
        pose.pose.position = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
        a, b, c = .012*i, -.01*i, .03*i
        # Independent Euler matrices for a synthetic camera observation.
        roll = [[1,0,0],[0,cos(a),-sin(a)],[0,sin(a),cos(a)]]
        pitch = [[cos(b),0,sin(b)],[0,1,0],[-sin(b),0,cos(b)]]
        yaw = [[cos(c),-sin(c),0],[sin(c),cos(c),0],[0,0,1]]
        forward, left, up = (np.array(yaw) @ pitch @ roll).T @ (fixed-position) - mount
        frame.objects[0].position = Point(x=float(-left), y=float(-up), z=float(forward))
        q = pose.pose.orientation
        x, y, z = a/2, b/2, c/2
        q.x = sin(x)*cos(y)*cos(z)-cos(x)*sin(y)*sin(z)
        q.y = cos(x)*sin(y)*cos(z)+sin(x)*cos(y)*sin(z)
        q.z = cos(x)*cos(y)*sin(z)-sin(x)*sin(y)*cos(z)
        q.w = cos(x)*cos(y)*cos(z)+sin(x)*sin(y)*sin(z)
        assert frames.add('pose', pose) is None
        output = frames.add('camera', frame)
        np.testing.assert_allclose(xyz(output.objects[0].position), fixed, atol=1e-9)


def test_nonzero_geographic_origin():
    np.testing.assert_allclose(offset(ORIGIN, (37.0001, -121.9999, 37.5)),
                               [8.901, 11.098, -.5], atol=.003)
    with pytest.raises(ValueError):
        offset(ORIGIN, (0., 0., 0.))


@pytest.mark.parametrize('bad', ['truth', 'invalid_ref', 'fault', 'nan', 'quaternion', 'zero'])
def test_fail_closed(bad):
    pose, _ = inputs()
    if bad == 'truth':
        pose.header.frame_id = WORLD
    elif bad == 'invalid_ref':
        pose.reference_valid = False
    elif bad == 'fault':
        pose.estimator_healthy = False
    elif bad == 'nan':
        pose.pose.position.x = float('nan')
    elif bad == 'quaternion':
        pose.pose.orientation.w = 0.
    else:
        pose.header.stamp.sec = 0
    with pytest.raises(ValueError):
        WorldFrames(ORIGIN, [0, 0, 0]).add('pose', pose)


def test_missing_depth_and_disabled():
    frames = WorldFrames(ORIGIN, [0, 0, 0])
    pose, frame = inputs()
    frame.objects[0].valid = False
    frames.add('pose', pose)
    obj = frames.add('camera', frame).objects[0]
    assert not obj.valid and all(map(isnan, xyz(obj.position)))
    pose, frame = inputs(2)
    frame.enabled = False
    frames.add('pose', pose)
    assert not frames.add('camera', frame).objects
