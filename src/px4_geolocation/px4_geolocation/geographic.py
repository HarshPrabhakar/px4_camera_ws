"""Simulated Baylands surface estimates. No GPS receiver or target pose input."""
from math import isfinite, nan

from pyproj import Transformer
from pyproj.enums import TransformDirection
from pyproj.exceptions import ProjError
from px4_camera_interfaces.msg import GeographicObject, GeographicObjectArray
from .world_geometry import WORLD

CRS = 'Simulated WGS84 3D (EPSG:4979), ellipsoidal height in metres'


class Geographic:
    def __init__(self, origin):
        lat, lon, height = origin
        self.tangent = Transformer.from_pipeline(
            f'+proj=topocentric +ellps=WGS84 +lat_0={lat} +lon_0={lon} +h_0={height}')
        # PyProj uses longitude first here. Public methods use named ROS field order.
        self.geodetic = Transformer.from_crs(4978, 4979, always_xy=True)

    def to_geographic(self, east, north, up):
        if not all(map(isfinite, (east, north, up))):
            raise ValueError('Non-finite ENU')
        ecef = self.tangent.transform(east, north, up, direction=TransformDirection.INVERSE,
                                      errcheck=True)
        lon, lat, height = self.geodetic.transform(*ecef, errcheck=True)
        if not (-90 <= lat <= 90 and -180 <= lon <= 180 and isfinite(height)):
            raise ValueError('Invalid WGS84 output')
        return lat, lon, height

    def to_enu(self, latitude, longitude, height):
        ecef = self.geodetic.transform(longitude, latitude, height,
                                       direction=TransformDirection.INVERSE, errcheck=True)
        return self.tangent.transform(*ecef, errcheck=True)

    def convert(self, frame):
        if frame.header.frame_id != WORLD:
            raise ValueError(f'Expected source frame {WORLD}')
        out = GeographicObjectArray(header=frame.header, enabled=frame.enabled, simulated=True,
                                    coordinate_reference=CRS)
        if not frame.enabled:
            return out
        for item in frame.objects:
            box, p = item.camera.box, item.position
            obj = GeographicObject(track_id=box.track_id, label=box.label,
                                   confidence=box.confidence, latitude_deg=nan,
                                   longitude_deg=nan, altitude_ellipsoid_m=nan)
            if item.valid and box.track_id > 0:
                try:
                    obj.latitude_deg, obj.longitude_deg, obj.altitude_ellipsoid_m = (
                        self.to_geographic(p.x, p.y, p.z))
                    obj.valid = True
                except (ValueError, ProjError):
                    pass  # Keep the ID and NaNs. Never reuse a previous coordinate.
            out.objects.append(obj)
        return out
