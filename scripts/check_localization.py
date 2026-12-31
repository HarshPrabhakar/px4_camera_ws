"""Private Gazebo + ROS integration check. Never connects to a running PX4 instance."""
from collections import OrderedDict
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from check_registration import ROOT, fixture, run


def scene(path):
    fixture(path)
    sdf = ET.parse(path)
    world = sdf.find('world')
    world.append(ET.fromstring('''<plugin filename="gz-sim-user-commands-system"
      name="gz::sim::systems::UserCommands"/>'''))
    link = world.find('model/link')
    for square in link.findall('visual'):
        link.remove(square)
    world.find('scene/background').text = '.55 .72 .9 1'
    link.append(ET.fromstring("""<visual name="ground">
      <pose>0 0 -1.45 0 0 0</pose><geometry><box><size>100 100 .1</size></box></geometry>
      <material><ambient>.26 .31 .23 1</ambient></material></visual>"""))
    for name, asset, pose in [
            ('suv', 'suv', '8 2 -1.4 0 0 -2.2'),
            ('person', 'standing%20person', '5 -1.6 -1.4 0 0 1.4')]:
        world.append(ET.fromstring(f"""<include><name>{name}</name>
          <uri>https://fuel.gazebosim.org/1.0/openrobotics/models/{asset}</uri>
          <static>true</static><pose>{pose}</pose></include>"""))
    sdf.write(path)


def check(launch):
    from field import Node, call
    from gz.msgs10.pose_pb2 import Pose
    from math import sin, cos
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from px4_camera_interfaces.msg import CameraBoxArray, CameraObjectArray
    from px4_geolocation.localization_node import OBJECTS, VIEW
    from px4_geolocation.registration_node import stamp

    transport = Node()
    rclpy.init()
    node = rclpy.create_node('localization_probe')
    frames = OrderedDict()

    def collect(key, msg):
        frames.setdefault(stamp(msg), {})[key] = msg
        if len(frames) > 10:
            frames.popitem(last=False)

    try:
        for key, topic, kind in [('detections', '/perception/detections', CameraBoxArray),
                                 ('tracks', '/perception/tracks', CameraBoxArray),
                                 ('objects', OBJECTS, CameraObjectArray), ('image', VIEW, Image)]:
            node.create_subscription(kind, topic, lambda m, k=key: collect(k, m), qos_profile_sensor_data)
        launch('./scripts/localization.sh', '--headless')
        launch('./scripts/detect.sh', '--track', '--headless')
        out = ROOT/'build/localization_check'
        out.mkdir(parents=True, exist_ok=True)
        deadline = time.monotonic()+35
        original = None
        step = 0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            for t, batch in list(frames.items()):
                if len(batch) < 4:
                    continue
                del frames[t]
                tracks = batch['tracks']
                result = batch['objects']
                assert all(m.header == tracks.header for m in batch.values())
                assert [o.box for o in result.objects] == list(tracks.boxes)
                assert all(box.track_id == 0 for box in batch['detections'].boxes)
                image = batch['image']
                bgr = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
                assert bgr.shape == (960, 1280, 3)
                valid = [o for o in result.objects if o.valid]
                person = next((o for o in valid if o.box.label == 'person'), None)
                car = next((o for o in valid if o.box.label in ('truck', 'car')), None)
                if not (person and car):
                    continue
                ids = (person.box.track_id, car.box.track_id)
                if original is None:
                    original = ids, person.position.x, car.position.x
                    assert cv2.imwrite(str(out/'camera.png'), bgr)
                    print(f'Initial IDs {ids}, X = {original[1]:.3f}, {original[2]:.3f} m')
                assert ids == original[0] and ids[0] != ids[1]
                if step < 12:
                    # Move only the test pedestrian in this private Gazebo partition.
                    step += 1
                    pose = Pose(name='person')
                    pose.position.x, pose.position.y, pose.position.z = 5., -1.6-.05*step, -1.4
                    pose.orientation.w, pose.orientation.z = cos(.7), sin(.7)
                    call(transport, 'set_pose', pose)
                elif person.position.x-original[1] > .48:
                    assert abs(car.position.x-original[2]) < .1
                    for o in valid:
                        p = o.position
                        print(f'#{o.box.track_id} {o.box.label} XYZ=({p.x:.3f},{p.y:.3f},{p.z:.3f}) '
                              f'R={o.range_m:.3f} m support={o.inliers}')
                        assert o.range_m >= p.z > 0 and o.inliers >= 5
                    assert cv2.imwrite(str(out/'moved.png'), bgr)
                    print('PASS: matching stamps, stable IDs, motion, depth and overlay', out)
                    return
        raise RuntimeError(f'No repeated multi-object match. Inspect {out} and sensor logs.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        run(Path(directory), scene, check)
