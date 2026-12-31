"""Camera-time pose sampling. All internal times are integer simulation ns."""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

SECOND = 1_000_000_000
MAX_GAP = SECOND // 10
NED_ENU = Rotation.from_matrix([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
FLU_FRD = Rotation.from_matrix(np.diag([1, -1, -1]))


def enu(north, east, down):
    return np.array([east, north, -down], dtype=float)


def attitude(wxyz):
    """Convert PX4 body FRD -> NED into ROS body FLU -> ENU, xyzw."""
    q = np.asarray(wxyz, dtype=float)
    if not .95 < np.linalg.norm(q) < 1.05:
        raise ValueError('Invalid PX4 attitude')
    return (NED_ENU * Rotation.from_quat(q[[1, 2, 3, 0]]) * FLU_FRD).as_quat()


class History:
    def __init__(self, size=256):
        self.samples = deque(maxlen=size)

    def add(self, stamp, value, epoch=0):
        if self.samples and stamp <= self.samples[-1][0]:
            return
        self.samples.append((stamp, value, epoch))

    def previous(self, stamp, limit):
        for t, value, _ in reversed(self.samples):
            if t <= stamp:
                return (value, stamp-t) if stamp-t <= limit else (None, None)
        return None, None

    def sample(self, stamp, rotation=False):
        """Never extrapolate, interpolate across a reset, or bridge a dropout."""
        if not self.samples or self.samples[-1][0] < stamp:
            return None
        b = None
        for a in reversed(self.samples):
            t, x, epoch = a
            if t == stamp:
                return (x, 0) if x is not None else None
            if t < stamp:
                if b is None or x is None or b[1] is None or b[2] != epoch:
                    return None
                gap = b[0]-t
                if gap > MAX_GAP:
                    return None
                fraction = (stamp-t)/gap
                if rotation:
                    rotations = Rotation.from_quat([x, b[1]])
                    return Slerp([0., 1.], rotations)(fraction).as_quat(), gap
                return x + (b[1]-x)*fraction, gap
            b = a
        return None


class State:
    def __init__(self):
        self.motion = History()
        self.orientation = History()
        self.health = History()
        self.fix = History()
        self.reference = History()
        self.offset_us = None
        self.sync_time = None

    def sync(self, msg):
        if msg.source_protocol != msg.SOURCE_PROTOCOL_DDS:
            return
        offset = msg.estimated_offset
        stamp = (msg.timestamp + offset)*1000
        if self.sync_time is not None and (stamp < self.sync_time or
                                           abs(offset-self.offset_us) > 50_000):
            self.__init__()
        self.offset_us, self.sync_time = offset, stamp

    def update(self, key, msg):
        if self.offset_us is None:
            return
        # PX4 uCDR applies the agent offset to both timestamp fields.
        raw = msg.timestamp if key == 'health' else msg.timestamp_sample
        t = (raw + self.offset_us)*1000
        if abs(t-self.sync_time) > 3*SECOND:
            return
        if key == 'motion':
            value = np.r_[enu(msg.x, msg.y, msg.z), enu(msg.vx, msg.vy, msg.vz)]
            if not (msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid
                    and np.isfinite(value).all()):
                value = None
            reference = None
            if (msg.xy_global and msg.z_global and abs(msg.ref_lat) <= 90
                    and abs(msg.ref_lon) <= 180 and np.isfinite(msg.ref_alt)):
                reference = (msg.ref_lat, msg.ref_lon, msg.ref_alt)
            self.reference.add(t, reference)
            epoch = (reference, msg.xy_reset_counter, msg.z_reset_counter, msg.vxy_reset_counter,
                     msg.vz_reset_counter, msg.heading_reset_counter)
            self.motion.add(t, value, epoch)
        elif key == 'orientation':
            try:
                q = attitude(msg.q)
            except ValueError:
                q = None
            self.orientation.add(t, q, msg.quat_reset_counter)
        elif key == 'health':
            fault = any(getattr(msg, k) for k in msg.get_fields_and_field_types()
                        if k.startswith('fs_'))
            self.health.add(t, msg.cs_tilt_align and msg.cs_yaw_align and not fault)
        elif key == 'fix':
            fix = (msg.lat, msg.lon, msg.alt)
            valid = (msg.lat_lon_valid and msg.alt_valid and np.isfinite(fix).all()
                     and abs(msg.lat) <= 90 and abs(msg.lon) <= 180)
            self.fix.add(t, fix if valid else None)

    def at(self, t, truth=False):
        if not truth:
            if self.sync_time is None or not -SECOND <= t-self.sync_time <= 3*SECOND:
                return None
            if not self.health.previous(t, 2*SECOND)[0]:
                return None
        motion = self.motion.sample(t)
        orientation = self.orientation.sample(t, rotation=True)
        if motion is None or orientation is None:
            return None
        fix, age = self.fix.previous(t, SECOND//2)
        reference, _ = self.reference.previous(t, MAX_GAP)
        return motion[0], orientation[0], max(motion[1], orientation[1]), fix, age, reference
