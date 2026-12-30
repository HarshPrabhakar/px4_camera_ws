"""Associate visible ByteTrack IDs with Baylands traffic and D435 centre depth."""
from dataclasses import dataclass
from math import atan2, hypot, tan
import re

import cv2
import numpy as np

from .follow_math import DEPTH_ORIGIN, RGB_ORIGIN, project

ROAD_TARGET = re.compile(r'road_demo_(car_[1-8]|runner_[1-8]_body)')
RGB_FOV, DEPTH_FOV = 1.74, 1.51843645


@dataclass
class Match:
    key: tuple
    box: tuple
    center: tuple
    distance: float
    point: np.ndarray
    velocity: np.ndarray


def center_range(depth, center, size, expected, tolerance):
    """Reproject the RGB box centre through both fixed camera extrinsics."""
    w, h = size
    u, v = center
    focal = w / (2*tan(RGB_FOV/2))
    ray = np.array([1., (w/2-u)/focal, (h/2-v)/focal])
    dh, dw = depth.shape
    # One refinement compensates for the baseline using measured surface depth.
    z = expected
    for _ in range(2):
        point = RGB_ORIGIN + ray * (z + DEPTH_ORIGIN[0] - RGB_ORIGIN[0])
        px = project(point, np.zeros(3), np.eye(3), DEPTH_ORIGIN, dw, dh, DEPTH_FOV)
        if px is None:
            return None
        x, y = px[:2]
        patch = depth[max(0, y-2):y+3, max(0, x-2):x+3]
        good = patch[np.isfinite(patch) & (patch > .3) & (patch < 20)]
        if good.size < 13:
            return None
        z = float(np.median(good))
        if abs(z-expected) > tolerance:
            return None
    return float(np.linalg.norm(ray)*(z + DEPTH_ORIGIN[0] - RGB_ORIGIN[0]))


def select(detections, size, depth, pos, rot, targets, locked=None):
    """No switching identities on occlusion, ambiguity or a recycled model name."""
    w, h = size
    matches = []
    for label, _, box, identity in detections:
        left, top, right, bottom = box
        center = ((left+right)//2, (top+bottom)//2)
        error = hypot(center[0]-w/2, center[1]-h/2)
        if locked is None and error > .27*w:
            continue
        candidates = []
        for name, (entity, point, velocity) in targets.items():
            person = name.endswith('_body')
            if person != (label == 'person') or not ROAD_TARGET.fullmatch(name):
                continue
            px = project(point, pos, rot, RGB_ORIGIN, w, h, RGB_FOV)
            if px and left <= px[0] <= right and top <= px[1] <= bottom:
                candidates.append(((identity, entity), point, velocity, px[2]))
        if len(candidates) != 1:
            continue
        key, point, velocity, expected = candidates[0]
        if locked is not None and locked != key:
            continue
        distance = center_range(depth, center, size, expected, .85 if label == 'person' else 3.4)
        if distance is not None and 3.5 < distance < 19.5:
            matches.append((error, Match(key, box, center, distance, point, velocity)))
    return min(matches, key=lambda pair: pair[0])[1] if matches else None


def guidance(match, pos, rot, altitude):
    """Track simulator motion with an 8 m horizontal centre gap and level altitude."""
    offset = match.point[:2] - (pos + rot @ RGB_ORIGIN)[:2]
    gap = float(np.linalg.norm(offset))
    if gap < 5.5 or match.distance < 4.5:
        return None
    direction = offset / gap
    speed = match.velocity + .85*(gap-8)*direction
    speed *= min(1., 4.5/max(.001, np.linalg.norm(speed)))
    yaw = atan2(offset[1], offset[0])
    if direction @ rot[:2, 0] < .85:
        speed[:] = 0
    return speed, yaw, float(np.clip(altitude-pos[2], -.5, .5))


def overlay(image, match, state):
    h, w = image.shape[:2]
    center = w//2, h//2
    color = (255, 230, 55)
    cv2.drawMarker(image, center, color, cv2.MARKER_CROSS, 54, 2)
    if match:
        x, y = match.center
        a, b, c, d = match.box
        cv2.rectangle(image, (a, b), (c, d), color, 3)
        cv2.line(image, center, (x, y), color, 2, cv2.LINE_AA)
        cv2.circle(image, (x, y), 6, (0, 80, 255), -1)
        state += (f'  #{match.key[0]}  {match.distance:.1f} m'
                  f'  dx {x-w//2:+d}  dy {y-h//2:+d} px')
    cv2.rectangle(image, (0, h-45), (w, h), (22, 25, 29), -1)
    scale = min(.85, (w-24)/cv2.getTextSize(state, 0, 1, 2)[0][0])
    cv2.putText(image, state, (12, h-13), 0, scale, color, 2, cv2.LINE_AA)
