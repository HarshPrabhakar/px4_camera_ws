"""Check the X500 stereo rig in a private, stationary Baylands simulation."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PX4 = Path(os.getenv('PX4_DIR', Path.home() / 'src/PX4-Autopilot'))
GZ = PX4 / 'Tools/simulation/gz'
MODEL = 'x500_mono_cam_d435'


def prepare(directory):
    world = ET.parse(GZ / 'worlds/baylands.sdf')
    include = ET.SubElement(world.find('world'), 'include')
    ET.SubElement(include, 'uri').text = 'model://' + MODEL
    ET.SubElement(include, 'name').text = MODEL + '_0'
    ET.SubElement(include, 'pose').text = '0 0 2.5 0 0 0'
    ET.SubElement(include, 'static').text = 'true'
    world.write(directory / 'check.sdf')
    config = ET.parse(GZ / 'server.config')
    plugins = config.find('plugins')
    for plugin in list(plugins):
        if not plugin.get('filename').startswith('gz-sim-'):
            plugins.remove(plugin)
    config.write(directory / 'server.config')
    os.environ['GZ_SIM_SERVER_CONFIG_PATH'] = str(directory / 'server.config')
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(map(str, [ROOT / 'models', GZ / 'models']))
    os.environ['GZ_PARTITION'] = 'stereo_check_' + uuid.uuid4().hex


def verify(server=None, name=MODEL + "_0", timeout=45, prefix=""):
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    node = Node()
    topics = {key: f'{prefix}/d435/{key}/image' for key in ('left', 'right', 'depth')}
    topics['rgb'] = f'/world/baylands/model/{name}/link/camera_link/sensor/camera/image'
    frames = {key: {} for key in topics}

    def receive(key, msg):
        stamp = msg.header.stamp
        frames[key][(stamp.sec, stamp.nsec)] = msg
        if len(frames[key]) > 5:
            frames[key].pop(next(iter(frames[key])))

    for key, topic in topics.items():
        if not node.subscribe(Image, topic, lambda msg, k=key: receive(k, msg)):
            raise RuntimeError(f'Cannot subscribe to {topic}')
    try:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and (server is None or server.poll() is None):
            time.sleep(.1)
            batch = {k: v.copy() for k, v in frames.items()}
            common = batch['left'].keys() & batch['right'].keys()
            if len(common) >= 2 and all(len(v) >= 2 for v in batch.values()):
                break
        else:
            print('Advertised topics:', node.topic_list())
            raise RuntimeError(f'Missing frames or stereo sync: {[(k,len(v)) for k,v in frames.items()]}')
        for key, items in batch.items():
            msg = items[max(common) if key in ('left', 'right') else max(items)]
            fmt = msg.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
            label = fmt.values_by_number[msg.pixel_format_type].name
            print(topics[key], msg.width, msg.height, label)
            expected = {'rgb': (1280, 960, 'RGB_INT8'), 'depth': (848, 480, 'R_FLOAT32')}
            if (msg.width, msg.height, label) != expected.get(key, (848, 480, 'L_INT8')):
                raise RuntimeError(f'Unexpected image format for {key}')
            if not msg.step or len(msg.data) != msg.height * msg.step:
                raise RuntimeError(f'Invalid frame size for {key}')
        if batch['left'][max(common)].data == batch['right'][max(common)].data:
            raise RuntimeError('Stereo frames are identical')
        print('PASS: distinct, timestamp-matched stereo frames plus RGB and simulated depth.')
    finally:
        for topic in topics.values():
            node.unsubscribe(topic)
        # Let Gazebo Transport drain in-flight callbacks before Python exits.
        del node
        time.sleep(.5)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        prepare(directory)
        with (directory / 'server.log').open('w') as log:
            server = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering',
                                       str(directory / 'check.sdf')], start_new_session=True,
                                      stdout=log, stderr=subprocess.STDOUT)
            try:
                verify(server)
            except Exception:
                print((directory / 'server.log').read_text(errors='replace')[-1800:])
                raise
            finally:
                if server.poll() is None:
                    os.killpg(server.pid, signal.SIGINT)
                    try:
                        server.wait(8)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGTERM)
                        server.wait(5)


if __name__ == '__main__':
    main()
