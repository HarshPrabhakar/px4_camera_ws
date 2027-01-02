"""Evaluator-only geometry. Never import this module in the estimator."""
import ctypes as ct
from math import degrees, radians
from pathlib import Path
import weakref
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from pyproj import Geod
from gz.math7 import Angle, SphericalCoordinates as S, Vector3d

ASSETS = {'field_car_1': 'hatchback', 'field_car_2': 'pickup', 'field_car_3': 'suv',
          **{f'field_person_{i}': 'standing%20person' for i in range(1, 5)}}
RIG = 'x500_mono_cam_0'
FUEL = Path.home()/'.gz/fuel/fuel.gazebosim.org/openrobotics/models'


def vector(p):
    return np.array([p.x, p.y, p.z])


def pose(p):
    q = p.orientation
    return vector(p.position), Rotation.from_quat([q.x, q.y, q.z, q.w])


def closest(history, stamp, limit):
    t = min(history, key=lambda k: abs(k-stamp), default=None)
    if t is not None and abs(t-stamp) <= limit:
        return history[t], (t-stamp)/1e6
    return None, None


class Mesh:
    def __init__(self, lib, folder):
        visual = ET.parse(folder/'model.sdf').find('model/link/visual')
        mesh = visual.find('geometry/mesh')
        path = folder/'meshes'/Path(mesh.findtext('uri')).name
        self.handle = lib.load_mesh(bytes(path))
        if not self.handle:
            raise ValueError(f'Cannot load {path}')
        weakref.finalize(self, lib.free_mesh, self.handle)
        self.cast = lib.first_hit
        self.scale = np.fromstring(mesh.findtext('scale', '1 1 1'), sep=' ')
        values = np.fromstring(visual.findtext('pose', '0 0 0 0 0 0'), sep=' ')
        self.translation = values[:3]
        self.inverse = Rotation.from_euler('xyz', values[3:]).inv()

    def hit(self, model, start, ray):
        p, r = model
        origin = self.inverse.apply(r.inv().apply(start-p)-self.translation)/self.scale
        direction = self.inverse.apply(r.inv().apply(ray))/self.scale
        return self.cast(self.handle, *origin, *direction)


def load_meshes(path, assets):
    lib = ct.CDLL(str(path))
    lib.load_mesh.argtypes, lib.load_mesh.restype = [ct.c_char_p], ct.c_void_p
    lib.first_hit.argtypes = [ct.c_void_p]+[ct.c_double]*6
    lib.first_hit.restype = ct.c_double
    lib.free_mesh.argtypes, lib.free_mesh.restype = [ct.c_void_p], None
    meshes = {}
    for asset in set(assets.values()):
        versions = [p.parent for p in (FUEL/asset).glob('*/model.sdf') if p.parent.name.isdigit()]
        if not versions:
            raise ValueError(f'No cached Fuel visual for {asset}')
        meshes[asset] = Mesh(lib, max(versions, key=lambda p: int(p.name)))
    return {name: meshes[asset] for name, asset in assets.items()}


def first_surface(models, meshes, start, ray):
    hits = [(mesh.hit(models[name], start, ray), name)
            for name, mesh in meshes.items() if name in models]
    z, name = min(hits, default=(np.inf, None))
    return (name, z) if np.isfinite(z) else (None, None)


def assign(candidates):
    """One nearest visible hit per entity. Reject ambiguous duplicate detections."""
    names = [name for name, _ in candidates]
    return [(name, z) if name and names.count(name) == 1 else (None, None)
            for name, z in candidates]


def spatial_errors(estimated, truth):
    delta = estimated-truth
    return dict(zip(('dx_m', 'dy_m', 'dz_m'), delta),
                horizontal_m=np.linalg.norm(delta[:2]), error3d_m=np.linalg.norm(delta))


class Reference:
    def __init__(self, origin, cameras, meshes, fixture=False):
        lat, lon, height = origin
        self.gz = S(S.EARTH_WGS84, Angle(radians(lat)), Angle(radians(lon)), height, Angle(0))
        self.geod = Geod(ellps='WGS84')
        self.rgb, self.depth = cameras['rgb'], cameras['depth']
        self.meshes = meshes
        self.fixture = fixture
        self.previous = {}

    def location(self, xyz):
        v = self.gz.position_transform(Vector3d(*xyz), S.LOCAL2, S.SPHERICAL)
        return degrees(v.x()), degrees(v.y()), v.z()

    def raw_error(self, models, name, point, image):
        # Cast a second ray through the nearest native depth pixel. Its sampling
        # direction differs from the RGB ray because the optical centres differ.
        p, r = models[RIG]
        d = self.depth
        start = p + r.apply(models['camera_link'][0] + np.subtract(d.origin, self.rgb.origin))
        forward, left, up = r.inv().apply(point-start)
        if not d.near < forward < d.far:
            return None
        x = round(d.width/2 - d.focal*left/forward)
        y = round(d.height/2 - d.focal*up/forward)
        if not (0 <= x < d.width and 0 <= y < d.height):
            return None
        ray = r.apply([1., (d.width/2-x)/d.focal, (d.height/2-y)/d.focal])
        entity, z = first_surface(models, self.meshes, start, ray)
        if entity != name:
            return None
        raw = np.ndarray((image.height, image.width), dtype='>f4' if image.is_bigendian else '<f4',
                         buffer=image.data, strides=(image.step, 4))[y, x]
        return float(raw)-z if np.isfinite(raw) and d.near < raw < d.far else None

    def evaluate(self, world, geo, estimate, models, raw, t, scenario, skew, raw_skew):
        origin, rotation = models[RIG]
        start = origin + rotation.apply(models['camera_link'][0])
        body = origin if self.fixture else origin + rotation.apply(models['base_link'][0])
        base = dict(stamp_ns=t, scenario=scenario, truth_skew_ms=skew,
                    native_skew_ms=raw_skew, observer_z_m=body[2])
        if estimate is not None and estimate.reference_valid and estimate.estimator_healthy:
            ref = self.gz.position_transform(Vector3d(radians(estimate.reference_latitude_deg),
                radians(estimate.reference_longitude_deg), estimate.reference_altitude_amsl_m),
                S.SPHERICAL, S.LOCAL2)
            position, attitude = pose(estimate.pose)
            base.update(pose_m=np.linalg.norm(position+[ref.x(), ref.y(), ref.z()]-body),
                        attitude_deg=degrees((attitude.inv()*rotation).magnitude()))
        geographic = {o.track_id: o for o in geo.objects} if geo and geo.simulated else {}
        rays, candidates = [], []
        for obj in world.objects:
            box = obj.camera.box
            ray = rotation.apply([1., (self.rgb.width-box.left-box.right)/(2*self.rgb.focal),
                                   (self.rgb.height-box.top-box.bottom)/(2*self.rgb.focal)])
            rays.append(ray)
            candidates.append(first_surface(models, self.meshes, start, ray))
        for obj, ray, (name, z) in zip(world.objects, rays, assign(candidates)):
            box = obj.camera.box
            valid = bool(obj.valid and np.isfinite(vector(obj.position)).all())
            row = dict(base, track_id=box.track_id, label=box.label, valid=int(valid))
            if not name or ('person' in name) != (box.label == 'person'):
                yield row
                continue
            target = start + z*ray
            old = self.previous.get(name)
            switch = old is not None and old[0] != box.track_id and 0 < t-old[1] <= 1e9
            self.previous[name] = (box.track_id, t)
            row.update(entity=name, id_switch=int(switch), truth_x=target[0], truth_y=target[1],
                       truth_z=target[2], range_m=np.linalg.norm(z*ray))
            if raw is not None:
                row['raw_depth_m'] = self.raw_error(models, name, target, raw)
            if valid:
                row.update(spatial_errors(vector(obj.position), target))
                row['axial_m'] = obj.camera.position.z-z
                g = geographic.get(box.track_id)
                if g and g.valid:
                    lat, lon, altitude = self.location(target)
                    row['geodesic_m'] = self.geod.inv(lon, lat, g.longitude_deg, g.latitude_deg)[2]
                    row['height_m'] = g.altitude_ellipsoid_m-altitude
            yield row
