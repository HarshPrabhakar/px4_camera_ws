"""Baylands ENU <- PX4 local ENU <- X500 base FLU <- RGB optical."""
from math import cos, radians, sin, sqrt
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from geometry_msgs.msg import Point, TransformStamped
from scipy.spatial.transform import Rotation

from px4_camera_interfaces.msg import WorldObject, WorldObjectArray
from .camera_geometry import OPTICAL, load_rig, translation
from .registration_node import FRAMES, stamp

WORLD = 'baylands_enu'
LOCAL = 'px4_local_enu'
BODY = 'x500_base_link'
RGB = FRAMES['rgb']


def baylands_origin(px4):
    gz = Path(px4)/'Tools/simulation/gz'
    coords = ET.parse(gz/'worlds/baylands.sdf').find('world/spherical_coordinates')
    if (coords is None or coords.findtext('surface_model') != 'EARTH_WGS84'
            or coords.findtext('world_frame_orientation') != 'ENU'
            or float(coords.findtext('heading_deg', '0')) != 0):
        raise ValueError('Expected unrotated WGS84 Baylands ENU')
    origin = tuple(float(coords.findtext(k)) for k in ('latitude_deg', 'longitude_deg', 'elevation'))
    if not np.isfinite(origin).all() or abs(origin[0]) > 90 or abs(origin[1]) > 180:
        raise ValueError('Invalid Baylands geographic reference')
    return origin


def calibration(px4, rig):
    origin = baylands_origin(px4)
    gz = Path(px4)/'Tools/simulation/gz'
    # The merged x500_base model and mono_cam are siblings in model coordinates.
    models = gz/'models'
    base = ET.parse(models/'x500_base/model.sdf').find('model')
    body = (translation(ET.parse(models/'x500/model.sdf').find('model')) +
            translation(base) + translation(base.find("link[@name='base_link']")))
    return origin, load_rig(px4, rig)['rgb'].origin - body


def offset(origin, reference):
    """First-order WGS84 tangent plane for nearby local origins, common height datum."""
    if not np.isfinite([origin, reference]).all():
        raise ValueError('Missing finite origin')
    lat, lon, h = origin
    phi = radians(lat)
    e2 = 6.6943799901413165e-3
    d = sqrt(1 - e2*sin(phi)**2)
    prime = 6378137.0/d
    meridian = prime*(1-e2)/(d*d)
    v = np.array([radians(reference[1]-lon)*(prime+h)*cos(phi),
                  radians(reference[0]-lat)*(meridian+h), reference[2]-h])
    if np.linalg.norm(v) > 1000:
        raise ValueError('PX4 reference outside the supported 1 km Baylands area')
    return v


def transform(parent, child, position, q, when=None):
    result = TransformStamped()
    result.header.frame_id = parent
    result.child_frame_id = child
    if when is not None:
        result.header.stamp = when
    p, r = result.transform.translation, result.transform.rotation
    p.x, p.y, p.z = map(float, position)
    r.x, r.y, r.z, r.w = map(float, q)
    return result


def mount_transform(mount):
    return transform(BODY, RGB, mount, Rotation.from_matrix(OPTICAL.T).as_quat())


def pose_transforms(msg, origin):
    if (msg.header.frame_id != LOCAL or stamp(msg) <= 0 or not msg.estimator_healthy
            or not msg.reference_valid or not 0 <= msg.interpolation_gap_s <= .1):
        raise ValueError('Need healthy synchronized PX4 pose with valid local reference')
    reference = (msg.reference_latitude_deg, msg.reference_longitude_deg,
                 msg.reference_altitude_amsl_m)
    p, r = msg.pose.position, msg.pose.orientation
    xyz = [p.x, p.y, p.z]
    q = np.array([r.x, r.y, r.z, r.w])
    norm = np.linalg.norm(q)
    if not np.isfinite(xyz).all() or not .999 < norm < 1.001:
        raise ValueError('Invalid position or quaternion')
    return [transform(WORLD, LOCAL, offset(origin, reference), [0, 0, 0, 1], msg.header.stamp),
            transform(LOCAL, BODY, xyz, q/norm, msg.header.stamp)]


def project(frame, tf):
    if (frame.header.frame_id != RGB or tf.child_frame_id != RGB
            or tf.header.frame_id != WORLD or stamp(frame) != stamp(tf) or stamp(frame) <= 0):
        raise ValueError('World transform must match the RGB exposure')
    p, r = tf.transform.translation, tf.transform.rotation
    rotation = Rotation.from_quat([r.x, r.y, r.z, r.w])
    result = WorldObjectArray(header=tf.header, enabled=frame.enabled)
    if not frame.enabled:
        return result
    for obj in frame.objects:
        point = obj.position
        optical = np.array([point.x, point.y, point.z])
        valid = bool(obj.valid and point.z > 0 and np.isfinite(optical).all())
        xyz = rotation.apply(optical) + [p.x, p.y, p.z] if valid else np.full(3, np.nan)
        result.objects.append(WorldObject(camera=obj, valid=valid, position=Point(
            x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))))
    return result
