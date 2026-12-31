"""Camera-only surface measurements from confirmed tracks and registered depth."""
from math import atan, hypot, isfinite, nan

import numpy as np
from geometry_msgs.msg import Point
from px4_camera_interfaces.msg import CameraObject, CameraObjectArray

from .depth_registration import sample_box
from .registration_node import FRAMES, stamp


def validate_frame(tracks, depth, info):
    if any(m.header.frame_id != FRAMES['rgb'] or stamp(m) != stamp(tracks)
           for m in (tracks, depth, info)):
        raise ValueError('Expected a common RGB optical frame and exact RGB stamp')
    w, h = info.width, info.height
    if not w or not h or (tracks.width, tracks.height) != (w, h) or (
            depth.width, depth.height) != (w, h):
        raise ValueError('Image dimensions disagree with the camera calibration')
    if depth.encoding != '32FC1' or depth.step < 4*w or len(depth.data) != h*depth.step:
        raise ValueError('Expected registered depth as 32FC1 metres')
    fx, fy, cx, cy = map(float, (info.k[0], info.k[4], info.k[2], info.k[5]))
    if not (all(map(isfinite, (fx, fy, cx, cy))) and fx > 0 and fy > 0
            and 0 <= cx < w and 0 <= cy < h and not any(info.d)):
        raise ValueError('Expected calibrated, undistorted pinhole intrinsics')
    return fx, fy, cx, cy


def localize(tracks, depth, info, limits):
    fx, fy, cx, cy = validate_frame(tracks, depth, info)
    result = CameraObjectArray(header=tracks.header, enabled=tracks.enabled)
    if not tracks.enabled:
        return result
    z_image = np.ndarray((info.height, info.width), buffer=depth.data,
                         dtype='>f4' if depth.is_bigendian else '<f4', strides=(depth.step, 4))
    seen = set()
    for box in tracks.boxes:
        if box.track_id == 0 or box.track_id in seen:
            raise ValueError('Missing or duplicate track ID')
        seen.add(box.track_id)
        u, v = (box.left+box.right)/2, (box.top+box.bottom)/2
        rx, ry = (u-cx)/fx, (v-cy)/fy
        item = CameraObject(box=box, u=u, v=v, horizontal_rad=atan(rx), vertical_rad=atan(ry),
                            position=Point(x=nan, y=nan, z=nan), range_m=nan, horizontal_m=nan)
        sample = sample_box(z_image, (box.left, box.top, box.right, box.bottom), limits=limits)
        if sample is not None:
            z, item.inliers = sample
            x, y = rx*z, ry*z
            item.position = Point(x=x, y=y, z=z)
            item.range_m = hypot(x, y, z)
            item.horizontal_m = hypot(x, z)
            item.valid = True
        result.objects.append(item)
    return result
