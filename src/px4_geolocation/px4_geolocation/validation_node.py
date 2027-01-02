"""Gazebo validation with optional display-only output. No feedback to perception."""
import argparse
from collections import Counter, OrderedDict, deque
import csv
from datetime import datetime
import os
from pathlib import Path
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from px4_camera_interfaces.msg import DronePose, GeographicObjectArray, WorldObjectArray

from .camera_geometry import load_rig
from .registration_node import stamp
from .validation import ASSETS, RIG, Reference, closest, load_meshes, pose
from .world_geometry import baylands_origin

FIELDS = ('stamp_ns scenario entity track_id label valid id_switch range_m observer_z_m '
          'truth_x truth_y truth_z dx_m dy_m dz_m horizontal_m error3d_m geodesic_m height_m '
          'raw_depth_m axial_m pose_m attitude_deg truth_skew_ms native_skew_ms').split()
TOPIC = '/world/baylands/pose/info'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mesh-lib', required=True)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--markers-only', action='store_true',
                        help='Publish display-only reference markers until stopped, without CSV capture')
    parser.add_argument('--fixture', action='store_true', help='Private check_accuracy scene only')
    parser.add_argument('--output', type=Path, default=Path('build/validation')/
                        datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    px4 = Path(os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot'))
    cameras = load_rig(px4, 'models/x500_mono_cam_d435/model.sdf')
    assets = {'person': 'standing%20person', 'suv': 'suv'} if args.fixture else ASSETS
    reference = Reference(baylands_origin(px4), cameras, load_meshes(args.mesh_lib, assets), args.fixture)
    required = {RIG, 'camera_link'}
    if not args.fixture:
        required.add('base_link')
    wanted = required | assets.keys()
    queue = deque(maxlen=256)
    data = {k: OrderedDict() for k in ('truth', 'pose', 'world', 'geo', 'depth', 'stage')}
    counts = Counter()

    def record(key, t, value):
        history = data[key]
        history[t] = value
        limit = {'depth': 18, 'truth': 200}.get(key, 96)
        if len(history) > limit:
            history.popitem(last=False)
            if key == 'world':
                counts['overflow'] += 1

    def receive(msg):
        t = msg.header.stamp
        queue.append((t.sec*10**9+t.nsec, {p.name: p for p in msg.pose if p.name in wanted}))

    def depth(msg):
        cam = cameras['depth']
        if (msg.header.frame_id == 'x500_d435_depth_optical' and msg.encoding == '32FC1' and msg.width == cam.width and msg.height == cam.height
                and msg.step >= cam.width*4 and len(msg.data) == msg.step*cam.height):
            record('depth', stamp(msg), msg)

    def consume(writer, final=False):
        while queue:
            t, models = queue.popleft()
            if required <= models.keys():
                record('truth', t, {name: pose(p) for name, p in models.items()})
        for t, (received, world) in list(data['world'].items()):
            if not final and time.monotonic()-received < .12:
                break
            del data['world'][t]
            if display and not world.enabled:
                display.publish(layer.update(world.header, []))
            if not world.enabled:
                reference.previous.clear()
                counts['disabled'] += 1
                continue
            stage = data['stage'].get(t) if args.fixture else 'baylands'
            if not stage:
                counts['transition'] += 1
                continue
            counts['enabled_frames'] += 1
            models, skew = closest(data['truth'], t, 25_000_000)
            if models is None:
                counts['no_truth_frames'] += 1
                continue
            image, raw_skew = closest(data['depth'], t, 17_000_000)
            if not world.objects:
                counts['empty_frames'] += 1
            rows = list(reference.evaluate(world, data['geo'].get(t), data['pose'].get(t),
                                           models, image, t, stage, skew, raw_skew))
            if display:
                display.publish(layer.update(world.header, references(world.header, rows)))
                continue
            for row in rows:
                counts['detections'] += 1
                counts['invalid'] += int(not row['valid'])
                counts['matched'] += int(bool(row.get('entity')))
                counts['scored'] += int('error3d_m' in row)
                writer.writerow(row)

    display = None
    rclpy.init()
    node = rclpy.create_node('x500_reference_display' if args.markers_only else 'x500_accuracy_validation')
    gz = Node()
    if not gz.subscribe(Pose_V, TOPIC, receive):
        raise RuntimeError(TOPIC)
    if args.markers_only:
        from visualization_msgs.msg import MarkerArray
        from .markers import Layer, references
        display = node.create_publisher(MarkerArray, '/localization/ground_truth', 5)
        layer = Layer()
    else:
        node.create_subscription(Image, '/camera/depth/image_raw', depth, QOS)
        node.create_subscription(DronePose, '/localization/drone_pose',
                                 lambda m: record('pose', stamp(m), m), QOS)
        node.create_subscription(GeographicObjectArray, '/localization/objects/geographic',
                                 lambda m: record('geo', stamp(m), m), QOS)

    last_stamp = -1

    def world_frame(m):
        nonlocal last_stamp
        if m.header.frame_id != 'baylands_enu':
            return
        t = stamp(m)
        if t == last_stamp:
            return
        if t < last_stamp:
            reference.previous.clear()
            for stream in data.values():
                stream.clear()
        last_stamp = t
        record('world', t, (time.monotonic(), m))

    node.create_subscription(WorldObjectArray, '/localization/objects/world', world_frame, QOS)
    if args.fixture:
        def stage(m):
            record('stage', m.stamp.sec*10**9+m.stamp.nanosec, m.frame_id)
        node.create_subscription(Header, '/validation/stage', stage, QOS)
    if display:
        node.create_timer(.04, lambda: consume(None))
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            gz.unsubscribe(TOPIC)
            node.destroy_node()
            rclpy.try_shutdown()
        return
    args.output.mkdir(parents=True, exist_ok=True)
    print('Validation output', args.output, flush=True)
    end = time.monotonic()+args.seconds
    try:
        with (args.output/'measurements.csv').open('x', newline='') as f:
            writer = csv.DictWriter(f, FIELDS, lineterminator='\n')
            writer.writeheader()
            try:
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.03)
                    consume(writer)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
            consume(writer, True)
    finally:
        gz.unsubscribe(TOPIC)
        node.destroy_node()
        rclpy.try_shutdown()
    print(dict(counts), flush=True)
    (args.output/'counts.txt').write_text(str(dict(counts))+'\n')
    if not counts["detections"]:
        raise SystemExit('No detections. Check field models, AI, poses and world output.')
    from .accuracy_report import report
    report(args.output)


if __name__ == '__main__':
    main()
