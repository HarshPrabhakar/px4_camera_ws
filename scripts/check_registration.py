"""Headless integration check with a private sensor-only Gazebo calibration scene."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET

from stereo import rig_xml
from check_stereo import GZ, ROOT, verify

RGB_TOPIC = '/world/baylands/model/x500_mono_cam_0/link/camera_link/sensor/camera/image'


def fixture(path):
    # Keep the bridge's expected link and frame names. No flight systems or vehicle.
    world = ET.fromstring("""<sdf version="1.9"><world name="baylands">
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
        <render_engine>ogre2</render_engine></plugin>
      <scene><ambient>1 1 1 1</ambient><background>0.05 0.05 0.05 1</background></scene>
      <model name="x500_mono_cam_0"><static>true</static><link name="camera_link"/></model>
      </world></sdf>""")
    link = world.find('world/model/link')
    link.append(ET.parse(GZ/'models/mono_cam/model.sdf').find('model/link/sensor'))
    link.extend(ET.fromstring(rig_xml()).findall('model/link/sensor'))
    for i, (front, y, z, size, color) in enumerate([
            (1.5, .55, .13, .42, '1 0 0'), (4., -.85, -.15, 1.05, '0 1 0'),
            (9., -5., 1., 2., '0 0 1')]):
        link.append(ET.fromstring(f"""<visual name="square{i}">
        <pose>{front+.01} {y} {z} 0 0 0</pose>
        <geometry><box><size>.02 {size} {size}</size></box></geometry>
        <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>
        </visual>"""))
    ET.ElementTree(world).write(path)


def run(tmp, scene=fixture, check=None):
    path = tmp/'fixture.sdf'
    scene(path)
    os.environ.update(GZ_PARTITION='reg_'+uuid.uuid4().hex, GZ_CAMERA_TOPIC=RGB_TOPIC,
                      ROS_DOMAIN_ID=str(40+uuid.uuid4().int % 55), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_LOG_DIR=str(tmp))
    processes = []

    def launch(*cmd):
        p = subprocess.Popen(cmd, cwd=ROOT, start_new_session=True)
        processes.append(p)
        return p

    try:
        launch('gz','sim','-s','-r','--headless-rendering',str(path))
        from gz.transport13 import Node
        transport = Node()
        deadline = time.monotonic()+30
        while not any(s.endswith('camera_info') for s in transport.topic_list()):
            if time.monotonic()>deadline or processes[0].poll() is not None:
                raise RuntimeError(transport.topic_list())
            time.sleep(.3)
        from gz.msgs10.camera_info_pb2 import CameraInfo
        from px4_geolocation.camera_geometry import load_rig
        from stereo import SDF, NAME
        from check_stereo import PX4
        import numpy as np

        cameras = load_rig(PX4, SDF)
        infos = {}
        for name in cameras:
            topic = (RGB_TOPIC.rsplit('/', 1)[0] if name == 'rgb'
                     else f'/{NAME}/d435/{name}') + '/camera_info'
            assert transport.subscribe(CameraInfo, topic, lambda m, k=name: infos.update({k: m}))
        verify(processes[0], NAME, prefix='/'+NAME)
        for name, cam in cameras.items():
            info = infos[name]
            assert (info.width, info.height) == (cam.width, cam.height)
            np.testing.assert_allclose(info.intrinsics.k, cam.matrix.ravel(), atol=.001)
            print(name, 'Gazebo intrinsics match SDF')
        for topic in transport.topic_list():
            if topic.endswith('/camera_info'):
                transport.unsubscribe(topic)
        launch('./scripts/view.sh', '--headless')
        launch('/usr/bin/python3', '-m', 'px4_camera.depth')
        launch('./scripts/register_depth.sh', '--headless')
        if check is None:
            verify_ros(cameras)
        else:
            check(launch)
        registration = processes[-1]
        registration.send_signal(signal.SIGINT)
        if registration.wait(8) != 0:
            raise RuntimeError('Registration shutdown failed')
        print('PASS: clean registration shutdown')
    finally:
        for p in reversed(processes):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(8)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()


def verify_ros(cameras):
    from collections import deque
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from px4_geolocation.registration_node import FRAMES, OUTPUT, pixels, preview, stamp
    from px4_geolocation.depth_registration import sample_box

    rclpy.init()
    node = rclpy.create_node('registration_probe')
    colors = deque(maxlen=8)
    depths = deque(maxlen=8)
    infos = {}
    node.create_subscription(Image, '/camera/image_raw', lambda m: colors.append(m), qos_profile_sensor_data)
    node.create_subscription(Image, OUTPUT, lambda m: depths.append(m), qos_profile_sensor_data)
    for name in FRAMES:
        node.create_subscription(CameraInfo, f'/camera/{name}/camera_info',
                                 lambda m, k=name: infos.update({k: m}), qos_profile_sensor_data)
    try:
        deadline = time.monotonic()+30
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            pairs = [(a, b) for a in colors for b in depths if stamp(a) == stamp(b)]
            if len(pairs) >= 2 and len(infos) == 2:
                break
        else:
            raise RuntimeError(f'Camera outputs missing: RGB={len(colors)}, depth={len(depths)}, '
                               f'CameraInfo={list(infos)}')
        for name, info in infos.items():
            assert info.header.frame_id == FRAMES[name]
            np.testing.assert_allclose(info.k, cameras[name].matrix.ravel())
        raw, registered = pairs[-1]
        assert registered.header == raw.header and registered.encoding == '32FC1'
        assert registered.step == raw.width*4 and registered.height == raw.height
        z = np.frombuffer(registered.data, '<f4').reshape(raw.height, raw.width)
        rgb = pixels(raw, 'rgb', cameras['rgb'])
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR) if raw.encoding == 'rgb8' else rgb
        out = ROOT/'build/registration_check'
        out.mkdir(exist_ok=True)
        view = preview(bgr, z, .3, 20)
        assert cv2.imwrite(str(out/'alignment.png'), cv2.resize(view, (1280, 480)))
        print('Preview:', out/'alignment.png')
        assert np.isnan(z[0, 0])
        for i, expected in enumerate([1.5, 4., 9.]):
            channel = bgr[:, :, 2-i]
            color = (channel > 140) & (bgr.sum(axis=2)-channel < 90)
            measured = np.abs(z-expected) < .04
            def bounds(mask):
                y, x = np.nonzero(mask)
                assert len(x) > 100, f'Missing plane {i}'
                return np.array([x.min(), y.min(), x.max()+1, y.max()+1])
            box = bounds(color)
            error = np.abs(box-bounds(measured))
            value, count = sample_box(z, box)
            print(f'Plane {expected} m: median={value:.4f} m, n={count}, edge errors={error} px')
            assert abs(value-expected) < .04 and max(error) <= 3
        print('PASS: real ROS bridges, stamps, CameraInfo, depth and RGB edge alignment')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        run(Path(directory))
