"""Controlled sensor-only validation. All Gazebo changes stay in a private partition."""
import argparse
from datetime import datetime
from pathlib import Path
import signal
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from check_registration import ROOT, run
from check_stereo import PX4
from check_world import moving_scene
from stereo import NAME


def scene(path):
    moving_scene(path)
    tree = ET.parse(path)
    world = tree.find('world')
    ET.SubElement(world, 'plugin', filename='gz-sim-scene-broadcaster-system',
                  name='gz::sim::systems::SceneBroadcaster')
    world.append(ET.fromstring("""<model name="screen"><static>true</static>
      <pose>3 15 -1 0 0 0</pose><link name="screen_link"><visual name="panel">
      <geometry><box><size>.06 .9 .8</size></box></geometry></visual></link></model>"""))
    tree.write(path)


def check(launch, output):
    from field import Node, call
    from gz.msgs10.pose_pb2 import Pose
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import Image
    from std_msgs.msg import Header
    from px4_camera_interfaces.msg import DronePose, WorldObjectArray
    from px4_geolocation.registration_node import OUTPUT, stamp
    from px4_geolocation.world_geometry import baylands_origin

    transport = Node()
    rclpy.init()
    node = rclpy.create_node('accuracy_scenario')
    states = node.create_publisher(DronePose, '/localization/drone_pose', qos)
    stages = node.create_publisher(Header, '/validation/stage', qos)
    depth = node.create_publisher(Image, '/validation/depth', qos)
    state = DronePose(estimator_healthy=True, reference_valid=True)
    state.header.frame_id = 'px4_local_enu'
    state.pose.orientation.w = 1.
    (state.reference_latitude_deg, state.reference_longitude_deg,
     state.reference_altitude_amsl_m) = baylands_origin(PX4)
    latest, start, phase = 0, 0, ''
    observed = set()

    def receive(image):
        nonlocal latest
        latest = stamp(image)
        state.header.stamp = image.header.stamp
        states.publish(state)
        if phase and latest >= start:
            stages.publish(Header(stamp=image.header.stamp, frame_id=phase))
        if phase == 'invalid_depth':
            image.data = np.full((image.height, image.width), np.nan, dtype='<f4').tobytes()
        depth.publish(image)

    def track(frame):
        if frame.objects:
            observed.add(stamp(frame))

    def move(name, x, y, z, yaw=0., roll=0., pitch=0.):
        cmd = Pose(name=name)
        cmd.position.x, cmd.position.y, cmd.position.z = x, y, z
        q = cmd.orientation
        q.x, q.y, q.z, q.w = Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
        call(transport, 'set_pose', cmd)
        if name == NAME:
            p, a = state.pose.position, state.pose.orientation
            p.x, p.y, p.z = float(x), float(y), float(z)
            a.x, a.y, a.z, a.w = q.x, q.y, q.z, q.w

    def wait_for(condition, timeout=25):
        deadline = time.monotonic()+timeout
        while not condition():
            if time.monotonic() > deadline:
                raise RuntimeError(f'Fixture stalled at {phase}, check sensor and detector logs')
            rclpy.spin_once(node, timeout_sec=.05)

    def stage(name, duration, motion=None):
        nonlocal phase, start
        phase, start = name, latest+500_000_000
        print('Stage', name, flush=True)
        wait_for(lambda: latest >= start)
        for i in range(1, int(duration*10)+1):
            if motion:
                motion(i/(duration*10))
            wait_for(lambda: latest >= start+i*100_000_000)
        phase = ''

    node.create_subscription(Image, OUTPUT, receive, qos)
    node.create_subscription(WorldObjectArray, '/localization/objects/world', track, qos)
    try:
        validator = launch('./scripts/validate.sh', '--fixture', '--seconds', '160',
                           '--output', str(output))
        launch('./scripts/geographic.sh')
        launch('./scripts/world.sh')
        launch('./scripts/localization.sh', '--headless', '--ros-args', '-r', OUTPUT+':=/validation/depth')
        launch('./scripts/detect.sh', '--track', '--headless')
        wait_for(lambda: len(observed) >= 6, 40)
        stage('static', 5)
        def traffic(f):
            move('person', 5+1.4*f, -1.6+.65*f, -1.4, 1.4)
            move('suv', 8+3*f, 2+1.3*f, -1.4, -2.2)
        stage('moving_targets', 9, traffic)
        def observer(f):
            move(NAME, .9*f, .4*f, .45*f, -.09*f, .07*f, .06*f)
        stage('moving_camera', 9, observer)
        move(NAME, 0., 0., 0.)
        move('person', 5., -1.6, -1.4, 1.4)
        move('screen', 3., -.94, -1., 0.)
        stage('partial_occlusion', 5)
        move('screen', 3., 15., -1.)
        stage('invalid_depth', 4)
        move('person', 24., -5., -1.4, 1.4)
        move('suv', 26., 6., -1.4, -2.2)
        stage('beyond_range', 6)
        wait_for(lambda: latest > start+5_000_000_000)
        validator.send_signal(signal.SIGINT)
        if validator.wait(15) != 0:
            raise RuntimeError('Validation node failed')
        import csv
        with (output/'measurements.csv').open() as f:
            rows = list(csv.DictReader(f))
        for phase_name in ('static', 'moving_targets', 'moving_camera', 'partial_occlusion'):
            assert any(r['error3d_m'] and r['scenario'] == phase_name for r in rows), phase_name
        for phase_name in ('invalid_depth', 'beyond_range'):
            sample = [r for r in rows if r['scenario'] == phase_name]
            assert sample and all(r['valid'] == '0' for r in sample), phase_name
        print('PASS: stationary, motion, occlusion and depth failure scenarios', output)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'build/validation'/
                        datetime.now().strftime('fixture_%Y%m%d_%H%M%S_%f'))
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        run(Path(directory), scene, lambda launch: check(launch, args.output.resolve()))
