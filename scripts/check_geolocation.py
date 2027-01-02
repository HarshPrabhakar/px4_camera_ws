"""Exercise replay, loss and recovery in a private ROS domain with Gazebo camera data."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid

from check_registration import ROOT, RGB_TOPIC
from check_world import moving_scene


def stop(p):
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
            raise


def capture(tmp):
    from px4_camera.camera import Camera, camera_message
    from px4_camera.depth import GZ_TOPIC, depth_message
    from px4_camera_interfaces.msg import DronePose
    from px4_geolocation.world_geometry import baylands_origin
    from check_stereo import PX4
    from rclpy.serialization import serialize_message
    import rosbag2_py as bag

    scene = tmp/'fixture.sdf'
    moving_scene(scene)
    server = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', str(scene)],
                              start_new_session=True)
    try:
        writer = bag.SequentialWriter()
        writer.open(bag.StorageOptions(uri=str(tmp/'inputs'), storage_id='mcap'),
                    bag.ConverterOptions('cdr', 'cdr'))
        topics = ['/camera/image_raw', '/camera/depth/image_raw', '/localization/drone_pose']
        for i, name in enumerate(topics):
            kind = 'sensor_msgs/msg/Image' if i < 2 else 'px4_camera_interfaces/msg/DronePose'
            writer.create_topic(bag.TopicMetadata(id=i+1, name=name, type=kind, serialization_format='cdr'))
        pose = DronePose(estimator_healthy=True, reference_valid=True)
        pose.header.frame_id = 'px4_local_enu'
        pose.pose.orientation.w = 1.
        (pose.reference_latitude_deg, pose.reference_longitude_deg,
         pose.reference_altitude_amsl_m) = baylands_origin(PX4)
        rgb, depth = Camera(RGB_TOPIC), Camera(GZ_TOPIC)
        try:
            deadline = time.monotonic()+45
            count = 0
            a = b = None
            while count < 42:
                if time.monotonic() > deadline or server.poll() is not None:
                    raise RuntimeError('Missing paired fixture images')
                if a is None:
                    a = rgb.read(.1)
                if b is None:
                    b = depth.read(.1)
                if a is None or b is None:
                    continue
                ta, tb = a.header.stamp, b.header.stamp
                skew = (ta.sec-tb.sec)*10**9 + ta.nsec-tb.nsec
                if abs(skew) > 17000000:
                    if skew < 0:
                        a = None
                    else:
                        b = None
                    continue
                image = camera_message(a, a.data)
                pose.header.stamp = image.header.stamp
                # Preserve original headers. Pace replay at 5 Hz for CPU-only hosts.
                for topic, msg in zip(topics, (image, depth_message(b), pose)):
                    writer.write(topic, serialize_message(msg), 10**9 + count*200000000)
                count += 1
                a = b = None
        finally:
            rgb.close()
            depth.close()
            del writer
    finally:
        stop(server)


def check(tmp):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from px4_camera_interfaces.msg import GeographicObjectArray, PersonObservationArray
    from rclpy.qos import qos_profile_sensor_data as qos
    from visualization_msgs.msg import MarkerArray
    rclpy.init()
    node = rclpy.create_node('check_geolocation')
    state = {}

    def people(msg):
        if msg.status == 'STALE' and not msg.people and not msg.single_candidate_id:
            state['cleared'] = True
        if msg.status != 'SINGLE':
            return
        assert msg.header.frame_id == 'baylands_enu' and msg.pose.header.stamp == msg.header.stamp
        assert len(msg.people) == 1 and 0 <= msg.join_age_ms < 350
        row = msg.people[0]
        assert row.measurement.camera.box.label == 'person'
        assert row.measurement.camera.box.track_id == row.estimate.track_id == msg.single_candidate_id > 0
        assert row.estimate.state == row.estimate.MEASURED and row.measurement.valid
        state['person'] = msg.single_candidate_id
        state.pop('cleared', None)

    node.create_subscription(PersonObservationArray, '/perception/people', people, qos)

    def fixes(msg):
        if any(o.valid for o in msg.objects):
            state['fix'] = True

    def markers(msg):
        if any(m.ns == 'Position' and m.action == m.ADD for m in msg.markers):
            state['marker'] = True

    def health(msg):
        state['status'] = msg.status[0].message

    node.create_subscription(GeographicObjectArray, '/localization/objects/geographic', fixes, qos)
    node.create_subscription(MarkerArray, '/localization/markers', markers, qos)
    node.create_subscription(DiagnosticArray, '/localization/health', health, qos)
    stack = subprocess.Popen(['./scripts/geolocation.sh', 'mode:=replay', 'headless:=true'],
                             cwd=ROOT, start_new_session=True)

    def wait_for(condition, seconds):
        end = time.monotonic()+seconds
        while not condition():
            if stack.poll() is not None or time.monotonic() > end:
                raise RuntimeError(f'Unexpected launcher state: {state}')
            rclpy.spin_once(node, timeout_sec=.15)

    try:
        wait_for(lambda: 'status' in state, 20)
        # The sensor fixture has already stopped. Replay only camera inputs
        # and known vehicle pose. No evaluator or simulator pose bridge.
        from px4_geolocation.perception import INPUTS
        assert not node.count_publishers('/localization/ground_truth')
        assert not node.count_publishers('/localization/drone_pose/truth')
        observed = node.get_subscriber_names_and_types_by_node('x500_person_observations', '/')
        assert {name for name, _ in observed if name != '/parameter_events'} == {
            name for name, _, _ in INPUTS.values()}
        outputs = node.get_publisher_names_and_types_by_node('x500_person_observations', '/')
        assert {name for name, _ in outputs} <= {'/rosout', '/parameter_events', '/perception/people'}
        print('PASS: six observation inputs, no truth or control endpoints', flush=True)
        for _ in range(2):
            state.clear()
            command = ['bash', '-c', 'source scripts/camera_env.sh && exec ros2 bag play "$@"',
                       'play', str(tmp/'inputs'), '--qos-profile-overrides-path',
                       str(ROOT/'config/geolocation_playback.yaml'),
                       '--disable-keyboard-controls', '--read-ahead-queue-size', '6']
            player = subprocess.Popen(command, cwd=ROOT, start_new_session=True)
            try:
                wait_for(lambda: state.get('fix') and state.get('marker') and
                         state.get('person') and state.get('status') == 'Streaming', 15)
                print('PASS: single measured person', state['person'], flush=True)
                print('PASS: replay produced valid geographic coordinates and 3D markers', flush=True)
            finally:
                stop(player)
            wait_for(lambda: state.get('cleared') and all(k in state.get('status', '') for k in ('rgb', 'depth', 'pose')), 8)
            print('PASS: input loss reported', flush=True)
    finally:
        stop(stack)
        node.destroy_node()
        rclpy.try_shutdown()
    if stack.returncode != 0:
        raise RuntimeError(f'Launcher exit {stack.returncode}')
    print('PASS: recovery and graceful shutdown')


if __name__ == '__main__':
    os.environ.update(GZ_PARTITION='geo_'+uuid.uuid4().hex, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_DOMAIN_ID=str(40+uuid.uuid4().int % 55))
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        os.environ['ROS_LOG_DIR'] = str(tmp/'logs')
        capture(tmp)
        check(tmp)
