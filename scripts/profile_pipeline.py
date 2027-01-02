"""Benchmark a separate ROS domain against live Baylands sensors and existing pose."""
import argparse
import csv
from importlib import import_module
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ROLES = ('viewer', 'depth', 'detector', 'registration_node', 'localization_node',
         'world_node', 'geographic_node', 'filter_node', 'pose_relay')
clock = time.monotonic_ns


def event(name, stamp=0, start=0):
    end = clock()
    trace.write(f'{end},{name},{stamp},{end-start if start else 0}\n')


def timed(cls, method, name):
    original = getattr(cls, method)

    def call(*args, **kwargs):
        start = clock()
        value = original(*args, **kwargs)
        event(name, start=start)
        return value
    setattr(cls, method, call)


def relay(domain):
    # Read only the stamped PX4 estimate. Never bridge commands or target poses.
    import rclpy
    from rclpy.context import Context
    from rclpy.qos import qos_profile_sensor_data as qos
    from px4_camera_interfaces.msg import DronePose
    source = Context()
    rclpy.init()
    source.init(domain_id=domain)
    reader = rclpy.create_node('profile_pose_reader', context=source)
    writer = rclpy.create_node('profile_pose_writer')
    topic = '/localization/drone_pose'
    pub = writer.create_publisher(DronePose, topic, qos)
    reader.create_subscription(DronePose, topic, pub.publish, qos)
    executor = rclpy.executors.SingleThreadedExecutor(context=source)
    executor.add_node(reader)
    while rclpy.ok():
        executor.spin_once(timeout_sec=.1)


def probe(role):
    """Instrument only these short-lived processes. No tracing in normal launches."""
    global trace
    trace = open(Path(os.environ['PROFILE_RUN'])/f'{os.getpid()}.events', 'w', buffering=1)
    if __name__ == '__mp_main__':
        from px4_camera.yolo import Yolo
        timed(Yolo, 'detect', 'inference')
        return
    if role == 'pose_relay':
        return relay(int(sys.argv[2]))
    from rclpy.publisher import Publisher
    from px4_geolocation.registration_node import stamp
    topics = {'/camera/depth/image_raw': 'depth_ros',
              '/camera/depth_registered/image_raw': 'registered',
              '/localization/objects/camera': 'localization',
              '/localization/objects/world': 'world',
              '/localization/objects/geographic': 'geographic',
              '/localization/objects/filtered': 'filtered'}
    publish = Publisher.publish

    def record(pub, msg):
        publish(pub, msg)
        key = topics.get(pub.topic_name)
        if key:
            event(key, stamp(msg))
            if key == 'geographic' and any(o.valid for o in msg.objects):
                event('valid_fix', stamp(msg))
    Publisher.publish = record
    package = 'px4_camera' if role in ROLES[:3] else 'px4_geolocation'
    module = import_module(package+'.'+role)
    if role in ('viewer', 'depth'):
        receive = module.Camera.receive

        def capture(camera, frame):
            t = frame.header.stamp
            event('gazebo_rgb' if role == 'viewer' else 'gazebo_depth', t.sec*10**9+t.nsec)
            receive(camera, frame)
        module.Camera.receive = capture
    elif role == 'detector':
        from px4_camera.bytetrack import ByteTracker
        timed(ByteTracker, 'update', 'tracking')
        timed(module.cv2, 'imshow', 'display')
        bgr = module.bgr_image

        def image(msg, *args):
            event('ros_rgb', stamp(msg))
            return bgr(msg, *args)
        module.bgr_image = image
    elif role == 'world_node':
        timed(module.Buffer, 'lookup_transform', 'tf_lookup')
        timed(module, 'project', 'transform')
    elif role == 'geographic_node':
        timed(module.Geographic, 'convert', 'conversion')
    elif role == 'registration_node':
        timed(module.Registration, '__call__', 'projection')
    sys.argv = [sys.argv[0], *sys.argv[2:]]
    module.main()


def summarize(directory, start, stop, samples):
    events = {}
    for path in directory.glob('*.events'):
        with path.open() as stream:
            for end, name, stamp, elapsed in csv.reader(stream):
                events.setdefault(name, []).append((int(end), int(stamp), int(elapsed)))
    metrics = {}

    def stats(key, values):
        if len(values):
            metrics[key+'_mean'] = np.mean(values)
            metrics[key+'_p95'] = np.percentile(values, 95)

    origins = {t: end for end, t, _ in events.get('gazebo_rgb', [])}
    # Source cadence over the full trace in simulation time, distinct from wall FPS.
    stamps = [t for _, t, _ in events.get('gazebo_rgb', [])]
    if len(stamps) > 1 and all(b > a for a, b in zip(stamps, stamps[1:])):
        metrics['gazebo_rgb_sim_hz'] = (len(stamps)-1)*1e9/(stamps[-1]-stamps[0])
    for name, records in sorted(events.items()):
        window = [(e, t, d) for e, t, d in records if start <= e < stop]
        count = len(window)
        metrics[name+'_hz'] = count*1e9/(stop-start)
        stats(name+'_ms', [d/1e6 for _, _, d in window if d])
        if name in ('ros_rgb', 'geographic', 'filtered'):
            delays = [(e-origins[t])/1e6 for e, t, _ in window if t in origins and e >= origins[t]]
            metrics[name+'_matched'] = len(delays)
            stats('rgb_to_'+name+'_ms', delays)
    for key in ('cpu_pct', 'ram_used_gib', 'gpu_pct', 'vram_mib'):
        stats(key, [s[key] for s in samples if key in s])
    with (directory/'summary.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['metric', 'value'])
        for key, value in metrics.items():
            writer.writerow([key, round(value, 4)])
            print(key, round(value, 3))
    return metrics


def sample():
    import psutil
    result = dict(cpu_pct=psutil.cpu_percent(), ram_used_gib=psutil.virtual_memory().used/2**30)
    try:
        raw = subprocess.check_output(['nvidia-smi', '-i', '0',
                                       '--query-gpu=utilization.gpu,memory.used',
                                       '--format=csv,noheader,nounits'], timeout=2, text=True)
        result['gpu_pct'], result['vram_mib'] = map(float, raw.split(','))
    except (ValueError, OSError, subprocess.SubprocessError):
        pass
    return result


def replay():
    """Exercise nonempty object arrays without sending replay data to live ROS."""
    from px4_camera_interfaces.msg import WorldObject, WorldObjectArray
    from px4_geolocation.geographic import Geographic
    from px4_geolocation.position_filter import FilterBank
    from px4_geolocation.world_geometry import WORLD, baylands_origin

    frames = {}
    with (ROOT/'reports/milestone6/baylands/measurements.csv').open() as f:
        for row in csv.DictReader(f):
            if not int(row['valid']) or not row['dx_m']:
                continue
            t = int(row['stamp_ns'])
            if t not in frames:
                msg = WorldObjectArray(enabled=True)
                msg.header.frame_id = WORLD
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t, 10**9)
                frames[t] = msg
            item = WorldObject(valid=True)
            item.camera.box.label = row['label']
            item.camera.box.track_id = int(row['track_id'])
            for axis in 'xyz':
                setattr(item.position, axis, float(row['truth_'+axis])+float(row['d'+axis+'_m']))
            frames[t].objects.append(item)
    converter = Geographic(baylands_origin(os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot')))
    bank = FilterBank()
    timings = []
    valid = 0
    for t in sorted(frames):
        msg = frames[t]
        start = clock()
        result = converter.convert(msg)
        middle = clock()
        bank.update(msg)
        timings.append(((middle-start)/1e6, (clock()-middle)/1e6))
        valid += sum(o.valid for o in result.objects)
    print('Recorded frames', len(frames), 'valid fixes', valid)
    for name, duration in zip(('conversion', 'filter'), np.asarray(timings).T):
        print(name, 'mean ms', round(duration.mean(), 4), 'p95 ms', round(np.percentile(duration, 95), 4))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=30, choices=range(5, 301), metavar='5..300')
    parser.add_argument('--domain', type=int, default=78, help='unused private ROS domain')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--replay', action='store_true', help='Offline Milestone 6 coordinate replay only')
    args = parser.parse_args()
    if args.replay:
        return replay()
    source = int(os.getenv('ROS_DOMAIN_ID', '0'))
    if source == args.domain or not 0 <= args.domain <= 101:
        parser.error('Choose a separate unused domain between 0 and 101')
    run = ROOT/'build/profiles'/time.strftime('%Y%m%d-%H%M%S')
    run.mkdir(parents=True)
    print('Profile directory', run, flush=True)
    rig = ['--rig', str(ROOT/'models/x500_mono_cam_d435/model.sdf')]
    display = ['--headless'] if args.headless else []
    options = dict(viewer=display, detector=[str(ROOT/'.models/yolox_s.onnx'), '--track', *display],
                   registration_node=[*rig, '--headless'], localization_node=['--headless'],
                   world_node=rig, pose_relay=[str(source)])
    children = {}
    samples = []
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    try:
        for role in ROLES:
            env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), PROFILE_RUN=str(run),
                       PROFILE_ROLE=role)
            with (run/(role+'.log')).open('w') as log:
                children[role] = subprocess.Popen(
                    [sys.executable, __file__, role, *options.get(role, [])], env=env,
                    cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(10)
        sample()
        start = clock()
        stop = start + args.seconds*10**9
        while clock() < stop:
            for role, child in children.items():
                if child.poll() is not None:
                    raise SystemExit(f'Check {run}/{role}.log')
            samples.append(sample())
            time.sleep(1)
    finally:
        for child in children.values():
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
        for child in children.values():
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
    metrics = summarize(run, start, stop, samples)
    if not metrics.get('valid_fix_hz'):
        print('No valid object fixes. These rates describe frame processing only.')
    required = ['gazebo_rgb_hz', 'ros_rgb_hz', 'inference_hz', 'tracking_hz',
                'gazebo_depth_hz', 'localization_hz', 'geographic_matched', 'filtered_matched']
    if not args.headless:
        required.append('display_hz')
    if not all(metrics.get(k) for k in required):
        raise SystemExit('Incomplete profile. Check sensor, pose and stage logs.')


if __name__ == '__main__':
    if os.getenv('PROFILE_ROLE'):
        probe(os.environ['PROFILE_ROLE'])
    else:
        main()
elif __name__ == '__mp_main__' and os.getenv('PROFILE_ROLE') == 'detector':
    probe('detector')
