"""Causal per-ID world position filtering. No ground-truth or control inputs."""
from collections import Counter
from dataclasses import dataclass
from math import atan2, degrees, isfinite, nan, sqrt

import numpy as np
from px4_camera_interfaces.msg import FilteredObject as Object, FilteredObjectArray

NS = 1_000_000_000
FRAME = 'baylands_enu'


@dataclass(frozen=True)
class Config:
    measurement_std: float = .045  # m, independent short-term noise per axis
    process_noise: float = 1.0     # white acceleration spectral density, m²/s³
    max_age: float = .6            # seconds of simulation time
    gate: float = 16.27            # squared Mahalanobis distance, 3 dimensions

    def __post_init__(self):
        if not all(isfinite(v) and v > 0 for v in vars(self).values()):
            raise ValueError('Filter settings must be finite and positive')


class Track:
    def __init__(self, label, xyz, t, config):
        self.label, self.config = label, config
        self.first = self.last = self.t = t
        self.samples = 1
        self.last_xyz = xyz
        # Three independent constant-velocity filters with identical noise.
        # Each column is [position, velocity] for one ENU axis. P is shared
        # across axes of this track only. Cross-axis covariance is zero.
        self.x = np.vstack([xyz, np.zeros(3)])
        self.variance = config.measurement_std**2
        self.p = np.diag([self.variance, 25.])

    def predict(self, t):
        dt = (t-self.t)/NS
        f = np.array([[1., dt], [0., 1.]])
        q = self.config.process_noise * np.array([[dt**3/3, dt**2/2], [dt**2/2, dt]])
        self.x = f @ self.x
        self.p = f @ self.p @ f.T + q
        self.t = t

    def correct(self, xyz):
        residual = xyz-self.x[0]
        innovation = self.p[0, 0]+self.variance
        dt = (self.t-self.last)/NS
        # An additional displacement bound protects the high-variance startup.
        if (np.linalg.norm(xyz-self.last_xyz) > 30.*dt + 6*self.config.measurement_std
                or residual @ residual > self.config.gate*innovation):
            return False
        gain = self.p[:, 0]/innovation
        self.x += np.outer(gain, residual)
        # Joseph form keeps the covariance positive under roundoff.
        a = np.eye(2)
        a[:, 0] -= gain
        self.p = a @ self.p @ a.T + self.variance*np.outer(gain, gain)
        self.last, self.last_xyz = self.t, xyz
        self.samples += 1
        return True

    def result(self, identity, t, rejected=False, lost=False):
        age = (t-self.last)/NS
        state = Object.LOST if lost else (Object.PREDICTED if age else Object.MEASURED)
        item = Object(track_id=identity, label=self.label, state=state,
                      measurement_age_ms=age*1000., outlier_rejected=rejected,
                      speed_mps=nan, heading_deg=nan)
        p, v = item.position, item.velocity
        p.x, p.y, p.z = (nan,)*3 if lost else map(float, self.x[0])
        item.position_covariance = np.full(9, nan) if lost else (np.eye(3)*self.p[0, 0]).ravel()
        item.velocity_valid = bool(not lost and self.samples >= 4 and self.last-self.first >= 250_000_000)
        v.x, v.y, v.z = (nan,)*3
        if item.velocity_valid:
            v.x, v.y, v.z = map(float, self.x[1])
            item.speed_mps = float(np.linalg.norm(self.x[1]))
            horizontal = np.linalg.norm(self.x[1, :2])
            if horizontal > max(.15, 2*sqrt(self.p[1, 1])):
                item.heading_valid = True
                item.heading_deg = degrees(atan2(v.x, v.y)) % 360
        return item


class FilterBank:
    def __init__(self, config=Config()):
        self.config = config
        self.tracks = {}
        self.t = None
        self.header = None

    def timeout(self):
        """Expire once without inventing new simulation timestamps."""
        if not self.tracks:
            return None
        out = FilteredObjectArray(header=self.header, enabled=True, stream_stale=True)
        out.objects = [track.result(i, self.t, lost=True) for i, track in self.tracks.items()]
        self.tracks.clear()
        return out

    def update(self, frame):
        if frame.header.frame_id != FRAME:
            raise ValueError('Expected baylands_enu')
        s = frame.header.stamp
        t = s.sec*NS+s.nanosec
        if t <= 0:
            raise ValueError('Missing simulation timestamp')
        if self.t is not None and t < self.t:
            self.tracks.clear()  # Simulation rewind. Never propagate across epochs.
        if t == self.t and frame.enabled:
            return None
        self.t, self.header = t, frame.header
        out = FilteredObjectArray(header=frame.header, enabled=frame.enabled)
        if not frame.enabled:
            self.tracks.clear()
            return out
        counts = Counter(obj.camera.box.track_id for obj in frame.objects)
        measurements = {}
        for obj in frame.objects:
            box, p = obj.camera.box, obj.position
            identity = box.track_id
            if not identity:
                continue
            track = self.tracks.get(identity)
            if counts[identity] != 1 or not box.label:
                if track:
                    out.objects.append(track.result(identity, t, lost=True))
                    del self.tracks[identity]
                continue
            if track and box.label != track.label:
                del self.tracks[identity]
            xyz = np.array([p.x, p.y, p.z])
            if obj.valid and np.isfinite(xyz).all():
                measurements[identity] = box.label, xyz
        for identity, track in list(self.tracks.items()):
            if t-track.last > self.config.max_age*NS:
                if identity not in measurements:
                    out.objects.append(track.result(identity, t, lost=True))
                del self.tracks[identity]
                continue
            track.predict(t)
            measurement = measurements.pop(identity, None)
            rejected = measurement is not None and not track.correct(measurement[1])
            out.objects.append(track.result(identity, t, rejected))
        for identity, (label, xyz) in measurements.items():
            track = self.tracks[identity] = Track(label, xyz, t, self.config)
            out.objects.append(track.result(identity, t))
        return out
