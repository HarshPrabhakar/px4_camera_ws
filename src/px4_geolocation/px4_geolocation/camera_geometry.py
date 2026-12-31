"""Calibration for the ideal, parallel X500 cameras in the existing SDF files."""
from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

# Gazebo forward/left/up vectors expressed in ROS optical right/down/forward.
OPTICAL = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    hfov: float
    near: float
    far: float
    origin: tuple  # metres, merged Gazebo model frame

    @property
    def focal(self):
        return self.width / (2 * math.tan(self.hfov / 2))

    @property
    def vfov(self):
        return 2 * math.atan(self.height / (2 * self.focal))

    @property
    def matrix(self):
        return np.array([[self.focal, 0., self.width/2],
                         [0., self.focal, self.height/2],
                         [0., 0., 1.]])

    def transform_to(self, other):
        transform = np.eye(4)
        transform[:3, 3] = OPTICAL @ (np.array(self.origin) - other.origin)
        return transform


def translation(element, relative_to=None):
    pose = element.find('pose')
    if pose is None:
        return np.zeros(3)
    values = np.array([float(x) for x in pose.text.split()])
    if (len(values) != 6 or not np.isfinite(values).all() or np.any(values[3:])
            or pose.get('relative_to') != relative_to):
        raise ValueError(f'Expected parallel, translation-only mount: {pose.text}')
    return values[:3]


def sensor(element, origin):
    camera = element.find('camera')
    if any(camera.find(tag) is not None for tag in ('distortion', 'lens')):
        raise ValueError('Custom lens or distortion requires new calibration')
    model = Camera(int(camera.findtext('image/width')), int(camera.findtext('image/height')),
                   float(camera.findtext('horizontal_fov')), float(camera.findtext('clip/near')),
                   float(camera.findtext('clip/far')), tuple(origin + translation(element)))
    if not (model.width > 0 and model.height > 0 and 0 < model.hfov < math.pi
            and 0 < model.near < model.far):
        raise ValueError('Invalid SDF camera geometry')
    return model


def load_rig(px4, rig):
    models = Path(px4)/'Tools/simulation/gz/models'
    vehicle = ET.parse(models/'x500_mono_cam/model.sdf').find('model')
    mount = next(i for i in vehicle.findall('include') if i.findtext('uri') == 'model://mono_cam')
    mono = ET.parse(models/'mono_cam/model.sdf').find('model')
    link = mono.find("link[@name='camera_link']")
    base = translation(mount) + translation(mono) + translation(link)
    cameras = {'rgb': sensor(link.find("sensor[@name='camera']"), base)}
    d435 = ET.parse(rig).find("model/link[@name='d435_link']")
    base += translation(d435, 'camera_link')
    for name in ('depth', 'left', 'right'):
        cameras[name] = sensor(d435.find(f"sensor[@name='d435_{name}']"), base)
    return cameras
