"""Plan the read-only simulation pipeline and monitor advancing exposure stamps."""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import qos_profile_sensor_data as QOS
from sensor_msgs.msg import CameraInfo
from px4_camera_interfaces.msg import (
    CameraBoxArray, CameraObjectArray, DronePose, FilteredObjectArray, GeographicObjectArray)
from .registration_node import stamp

STREAMS = {
    'rgb': ('/camera/rgb/camera_info', CameraInfo, 'check view.sh and the Gazebo camera'),
    'depth': ('/camera/depth/camera_info', CameraInfo, 'check depth.sh and stereo.py status'),
    'tracks': ('/perception/tracks', CameraBoxArray, 'check detect.sh --track'),
    'pose': ('/localization/drone_pose', DronePose, 'check the DDS agent and PX4 estimator'),
    'xyz': ('/localization/objects/camera', CameraObjectArray, 'check registration and exact stamps'),
    'geo': ('/localization/objects/geographic', GeographicObjectArray, 'check pose and world TF'),
    'filter': ('/localization/objects/filtered', FilteredObjectArray, 'check world observations'),
}


def plan(cfg):
    if isinstance(cfg, dict):
        cfg = {'person_memory': 2.5, **cfg}
    flags = {'headless', 'agent', 'rviz', 'panel', 'truth'}
    limits = {'person_memory': (0, 5), 'sync_ms': (0, 20), 'confidence': (0.000001, 1),
              'stale_seconds': (.5, 60), 'measurement_std': (.001, 10)}
    keys = flags | limits.keys() | {'device', 'mode', 'switch_axis'}
    if not isinstance(cfg, dict) or set(cfg) != keys:
        raise ValueError(f'Use exactly the keys in config/geolocation.yaml: {sorted(keys)}')
    for key in flags:
        if type(cfg[key]) is not bool:
            raise ValueError(f'{key} requires true or false')
    for key, (low, high) in limits.items():
        value = cfg[key]
        if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f'{key} must be between {low} and {high}')
    if 0 < cfg['person_memory'] < .35:
        raise ValueError('person_memory must be zero or at least 0.35 s')
    mode, axis = cfg['mode'], cfg['switch_axis']
    if mode not in ('live', 'console', 'replay') or cfg['device'] not in ('auto', 'gpu', 'cpu'):
        raise ValueError('Use live, console or replay and device auto, gpu or cpu')
    if axis is not None and (type(axis) is not int or not 4 <= axis <= 255):
        raise ValueError('switch_axis must be null or an auxiliary joystick axis (4 to 255)')
    jobs = {}
    hidden = ['--headless'] if cfg['headless'] else []
    if mode != 'replay':
        if cfg['agent']:
            jobs['agent'] = ['pose.sh', 'agent']
        if mode == 'live':
            jobs['rgb'] = ['view.sh', *hidden]
        jobs['depth'] = ['depth.sh']
        jobs['pose'] = ['pose.sh']
    jobs['registration'] = ['register_depth.sh', '--headless', '--sync-ms', str(cfg['sync_ms'])]
    if mode != 'console':
        jobs['detector'] = ['detect.sh', '--track', '--device', cfg['device'],
                            '--person-memory', str(cfg['person_memory']),
                            '--confidence', str(cfg['confidence']), *hidden]
        if mode == 'live' and axis is not None:
            jobs['detector'] += ['--switch-axis', str(axis)]
    jobs['xyz'] = ['localization.sh', '--headless']
    jobs['world'] = ['world.sh']
    jobs['geo'] = ['geographic.sh']
    jobs['filter'] = ['filter.sh', '--measurement-std', str(cfg['measurement_std'])]
    jobs['display'] = ['rviz.sh']
    if hidden or not cfg['rviz']:
        jobs['display'].append('--markers-only')
    if not hidden and cfg['panel']:
        jobs['display'].append('--panel')
    if cfg['truth'] and mode != 'replay':
        jobs['display'].append('--truth')
    return jobs


class Health:
    def __init__(self, timeout):
        self.timeout = timeout
        self.seen = {}

    def receive(self, key, msg, now):
        t = stamp(msg)
        if t <= 0 or (key == 'pose' and not (msg.estimator_healthy and msg.reference_valid)):
            self.seen.pop(key, None)
            return
        if getattr(msg, 'stream_stale', False):
            self.seen.pop(key, None)
            return
        if key not in self.seen or t != self.seen[key][0]:
            self.seen[key] = (t, now, getattr(msg, 'enabled', True))

    def report(self, now):
        missing = [k for k in STREAMS if k not in self.seen or now-self.seen[k][1] >= self.timeout]
        if missing:
            return 'Waiting for ' + ', '.join(missing) + ' — ' + STREAMS[missing[0]][2], missing
        return ('Streaming' if self.seen['tracks'][2] else 'AI off'), []


def main():
    import sys
    health = Health(float(sys.argv[1]))
    rclpy.init()
    node = rclpy.create_node('x500_pipeline_health')
    pub = node.create_publisher(DiagnosticArray, '/localization/health', 2)
    for key, (topic, kind, _) in STREAMS.items():
        node.create_subscription(kind, topic, lambda m, k=key: health.receive(k, m, time.monotonic()), QOS)
    previous = None

    def check():
        nonlocal previous
        message, missing = health.report(time.monotonic())
        if sys.argv[2] == 'replay' and {'rgb', 'depth', 'pose'}.intersection(missing):
            message = message.split(' — ')[0] + ' — check bag playback and input topics'
        info = DiagnosticStatus(name='X500 geolocation', hardware_id='Baylands SITL',
                                level=DiagnosticStatus.WARN if missing else DiagnosticStatus.OK,
                                message=message)
        info.values = [KeyValue(key=k, value='missing or stale' if k in missing else 'fresh')
                       for k in STREAMS]
        out = DiagnosticArray(status=[info])
        out.header.stamp = node.get_clock().now().to_msg()
        pub.publish(out)
        if previous != message:
            log = node.get_logger()
            if missing:
                log.warning(message)
            else:
                log.info(message)
            previous = message

    node.create_timer(.5, check)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
