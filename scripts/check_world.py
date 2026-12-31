"""Private moving sensor fixture. No PX4 instance, target pose feedback or flight commands."""
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from check_localization import scene
from check_registration import run
from check_stereo import GZ
from stereo import NAME


def moving_scene(path):
    scene(path)
    tree = ET.parse(path)
    world = tree.find('world')
    link = world.find('model/link')
    # Place the fixture camera at the measured FLU offset from base_link.
    ET.SubElement(link, 'pose').text = '.12 .03 .002 0 0 0'
    ground = link.find('visual')
    link.remove(ground)
    floor = ET.SubElement(world, 'model', name='floor')
    ET.SubElement(floor, 'static').text = 'true'
    ET.SubElement(floor, 'link', name='fixed').append(ground)
    tree.write(path)


def check(launch):
    from field import Node, call
    from gz.msgs10.pose_pb2 import Pose
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import CameraInfo
    from px4_camera_interfaces.msg import DronePose, WorldObjectArray
    from px4_geolocation.registration_node import stamp

    coords = ET.parse(GZ/'worlds/baylands.sdf').find('world/spherical_coordinates')
    rclpy.init()
    node = rclpy.create_node('moving_camera_fixture')
    transport = Node()
    publisher = node.create_publisher(DronePose, '/localization/drone_pose', qos)
    pose = DronePose(estimator_healthy=True, reference_valid=True)
    pose.header.frame_id = 'px4_local_enu'
    pose.reference_latitude_deg = float(coords.findtext('latitude_deg'))
    pose.reference_longitude_deg = float(coords.findtext('longitude_deg'))
    pose.reference_altitude_amsl_m = float(coords.findtext('elevation'))
    pose.pose.orientation.w = 1.
    samples = []
    latest = 0
    cutoff = 0

    def camera(info):
        nonlocal latest
        latest = stamp(info)
        if latest >= cutoff:
            pose.header.stamp = info.header.stamp
            publisher.publish(pose)

    def receive(msg):
        if stamp(msg) < cutoff or msg.header.frame_id != 'baylands_enu':
            return
        for obj in msg.objects:
            if obj.valid and obj.camera.box.label == 'person':
                p, c = obj.position, obj.camera.position
                samples.append((obj.camera.box.track_id, [p.x, p.y, p.z], [c.x, c.y, c.z]))

    node.create_subscription(CameraInfo, '/camera/rgb/camera_info', camera, qos)
    node.create_subscription(WorldObjectArray, '/localization/objects/world', receive, qos)
    try:
        launch('./scripts/world.sh')
        launch('./scripts/localization.sh', '--headless')
        launch('./scripts/detect.sh', '--track', '--headless')
        points, rays, ids = [], [], set()
        for i in range(7):
            if i:
                command = Pose(name=NAME)
                p = pose.pose.position
                command.position.x = p.x = .10*i
                command.position.y = p.y = .06*i
                command.position.z = p.z = .02*i
                q = pose.pose.orientation
                q.x, q.y, q.z, q.w = map(float, Rotation.from_euler(
                    'xyz', [.6*i, .4*i, -1.3*i], degrees=True).as_quat())
                command.orientation.x, command.orientation.y = q.x, q.y
                command.orientation.z, command.orientation.w = q.z, q.w
                call(transport, 'set_pose', command)
                cutoff = latest + 400_000_000  # Exclude transition exposures.
            samples.clear()
            end = time.monotonic()+25
            while len(samples) < 4:
                if time.monotonic() > end:
                    raise RuntimeError(f'No stable person samples at step {i}')
                rclpy.spin_once(node, timeout_sec=.1)
            ids.update(s[0] for s in samples)
            points.append(np.median([s[1] for s in samples], axis=0))
            rays.append(np.median([s[2] for s in samples], axis=0))
            print(f'Step {i} optical={rays[-1].round(3)} ENU={points[-1].round(3)}', flush=True)
        change = np.linalg.norm(rays[-1]-rays[0])
        residual = np.max(np.linalg.norm(np.asarray(points)-points[0], axis=1))
        print(f'IDs={ids} camera shift={change:.3f} m maximum world shift={residual:.3f} m')
        assert len(ids) == 1 and change > .4 and residual < .2
        print('PASS: stationary person under translation, roll, pitch and yaw')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        run(Path(directory), moving_scene, check)
