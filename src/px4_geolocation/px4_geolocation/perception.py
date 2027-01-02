"""Read-only, exposure-matched person observations for X500 simulation."""
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from px4_camera_interfaces.msg import (
    CameraBoxArray, CameraObjectArray, DronePose, FilteredObjectArray,
    PersonObservation, PersonObservationArray, WorldObjectArray)

from .camera_geometry import load_rig, OPTICAL
from .object_localization import localize
from .registration_node import camera_info, stamp
from .world_geometry import LOCAL, RGB, WORLD, calibration, pose_transforms

INPUTS = {
    'tracks': ('/perception/tracks', CameraBoxArray, RGB),
    'depth': ('/camera/depth_registered/image_raw', Image, RGB),
    'pose': ('/localization/drone_pose', DronePose, LOCAL),
    'camera': ('/localization/objects/camera', CameraObjectArray, RGB),
    'world': ('/localization/objects/world', WorldObjectArray, WORLD),
    'filter': ('/localization/objects/filtered', FilteredObjectArray, WORLD),
}
OUTPUT = '/perception/people'
MAX_AGE = .35
MAX_SIGMA = .25


def xyz(point):
    return np.array([point.x, point.y, point.z])


def index(rows, key):
    result = {}
    for row in rows:
        identity = key(row)
        if not identity or identity in result:
            raise ValueError('invalid or duplicate track ID')
        result[identity] = row
    return result


def measured(obj):
    if (obj is None or obj.label != 'person' or obj.state != obj.MEASURED
            or obj.outlier_rejected or obj.measurement_age_ms != 0.
            or not np.isfinite(xyz(obj.position)).all()):
        return False
    cov = np.asarray(obj.position_covariance).reshape(3, 3)
    if not np.isfinite(cov).all() or not np.allclose(cov, cov.T):
        return False
    eigen = np.linalg.eigvalsh(cov)
    return (0 < eigen[0] and eigen[-1] <= MAX_SIGMA**2
            and (not obj.velocity_valid or np.isfinite(xyz(obj.velocity)).all()))


class Perception:
    def __init__(self, px4, rig):
        self.origin, self.mount = calibration(px4, rig)
        cameras = load_rig(px4, rig)
        rgb, depth = cameras['rgb'], cameras['depth']
        shift = depth.transform_to(rgb)[2, 3]
        self.limits = depth.near+shift, depth.far+shift
        self.info = camera_info(rgb, Header(frame_id=RGB))
        self.latest = {}
        self.pending = {k: {} for k in INPUTS}
        self.consumed = -1
        self.expiry = None
        self.last_header = Header(frame_id=WORLD)

    def invalidate(self, reason):
        self.expiry = None
        for queue in self.pending.values():
            queue.clear()
        return PersonObservationArray(header=self.last_header, status=reason)

    def tick(self, now):
        if self.expiry is not None and now >= self.expiry:
            return self.invalidate('STALE')
        return None

    def add(self, key, msg, now):
        t = stamp(msg)
        if msg.header.frame_id != INPUTS[key][2] or t <= 0:
            return self.invalidate('INVALID_FRAME')
        if t < self.latest.get(key, t):
            self.latest.clear()
            self.consumed = -1
            self.last_header = Header(frame_id=WORLD)
            return self.invalidate('CLOCK_RESET')
        if getattr(msg, 'stream_stale', False) or not getattr(msg, 'enabled', True):
            self.consumed = max(t, self.consumed)
            self.last_header = Header(frame_id=WORLD, stamp=msg.header.stamp)
            return self.invalidate('STALE' if getattr(msg, 'stream_stale', False) else 'AI_OFF')
        if t == self.latest.get(key) or t <= self.consumed:
            return None
        self.latest[key] = t
        if self.expiry is None:
            self.expiry = now + MAX_AGE
        queue = self.pending[key]
        queue[t] = now, msg
        if len(queue) > 12:
            del queue[next(iter(queue))]
        if not all(t in q for q in self.pending.values()):
            return None
        batch = {k: q[t][1] for k, q in self.pending.items()}
        first = min(q[t][0] for q in self.pending.values())
        for q in self.pending.values():
            while q and next(iter(q)) <= t:
                del q[next(iter(q))]
        self.consumed = t
        self.last_header = Header(frame_id=WORLD, stamp=msg.header.stamp)
        self.expiry = first + MAX_AGE
        if now >= self.expiry or max(self.latest.values())-t > MAX_AGE*1e9:
            return self.invalidate('STALE')
        out = PersonObservationArray(header=self.last_header, join_age_ms=(now-first)*1000.)
        try:
            self.join(out, **batch)
        except ValueError as exc:
            return self.invalidate('INVALID: '+str(exc))
        return out

    def join(self, out, tracks, depth, pose, camera, world, filter):
        local, body = pose_transforms(pose, self.origin)
        base = xyz(local.transform.translation) + xyz(body.transform.translation)
        q = body.transform.rotation
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        boxes = index(tracks.boxes, lambda b: b.track_id)
        optical = index(camera.objects, lambda o: o.box.track_id)
        objects = index(world.objects, lambda o: o.camera.box.track_id)
        estimates = index(filter.objects, lambda o: o.track_id)
        if boxes.keys() != optical.keys() or boxes.keys() != objects.keys():
            raise ValueError('incomplete measured IDs')
        # Independently check only the person ROIs against this exposure's
        # registered buffer. localize uses a strided view, never a full copy.
        persons = [b for b in tracks.boxes if b.label == 'person']
        subset = CameraBoxArray(header=tracks.header, enabled=True, boxes=persons,
                                width=tracks.width, height=tracks.height)
        self.info.header = tracks.header
        checked = localize(subset, depth, self.info, self.limits)
        out.pose = pose
        for item in checked.objects:
            box = item.box
            identity = box.track_id
            obj, estimate = objects[identity], estimates.get(identity)
            if (not item.valid or not 0 < box.confidence <= 1 or not obj.valid
                    or optical[identity] != item or obj.camera != item or not measured(estimate)):
                continue
            expected = base + rotation.apply(self.mount + OPTICAL.T @ xyz(item.position))
            if not np.allclose(xyz(obj.position), expected, rtol=0, atol=1e-4):
                continue
            out.people.append(PersonObservation(measurement=obj, estimate=estimate))
        if not persons:
            out.status = 'NO_PERSON'
        elif len(out.people) != len(persons):
            out.status = 'INCOMPLETE'
        elif len(persons) > 1:
            out.status = 'MULTIPLE'
        else:
            out.status = 'SINGLE'
            out.single_candidate_id = persons[0].track_id


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rig', type=Path, required=True)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    state = Perception(Path(os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot')), args.rig)
    rclpy.init()
    node = rclpy.create_node('x500_person_observations')
    qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(PersonObservationArray, OUTPUT, qos)
    previous = None

    def send(out):
        nonlocal previous
        if out is None:
            return
        status = out.status, out.single_candidate_id
        if status != previous:
            node.get_logger().info(f'{OUTPUT} {out.status} candidate={out.single_candidate_id}')
            previous = status
        publisher.publish(out)

    for key, (name, kind, _) in INPUTS.items():
        node.create_subscription(kind, name, lambda m, k=key: send(state.add(k, m, time.monotonic())), qos)
    node.create_timer(.05, lambda: send(state.tick(time.monotonic())))
    node.get_logger().info('Waiting for measured tracks, registered depth, camera, pose, world and filter')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
