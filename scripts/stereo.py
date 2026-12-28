"""Mount the D435 sensors on the existing Baylands X500 without restarting SITL."""
import argparse
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node

from check_stereo import ROOT, MODEL, verify
from field import call

NAME = 'x500_mono_cam_0'
PREFIX = '/' + NAME
OUT = ROOT / 'build/stereo_mount'
SDF = ROOT / 'models' / MODEL / 'model.sdf'
SOURCE = ROOT / 'plugins/StereoMount.cc'


def rig_xml():
    # Reuse the existing optics, translating their poses into camera_link coordinates.
    link = ET.parse(SDF).find("./model/link[@name='d435_link']")
    offset = list(map(float, link.findtext('pose').split()))
    if link.find('pose').get('relative_to') != 'camera_link' or any(offset[3:]):
        raise ValueError('Expected translation-only D435 mount relative to camera_link')
    link.remove(link.find('pose'))
    link.remove(link.find('inertial'))
    for child in link:
        pose = list(map(float, child.findtext('pose', '0 0 0 0 0 0').split()))
        if child.find('pose') is None:
            ET.SubElement(child, 'pose')
        child.find('pose').text = ' '.join(str(a+b) for a, b in zip(offset, pose))
        if child.tag == 'sensor':
            child.find('topic').text = PREFIX + child.findtext('topic')
        else:
            child.set('name', 'd435_' + child.get('name'))
    return '<sdf version="1.9"><model name="rig">' + ET.tostring(link, encoding='unicode') + '</model></sdf>'


def build():
    OUT.mkdir(parents=True, exist_ok=True)
    plugin = OUT / 'libStereoMount.so'
    if plugin.exists() and all(p.stat().st_mtime < plugin.stat().st_mtime
                               for p in (SOURCE, SDF, Path(__file__))):
        return plugin
    (OUT / 'rig.hh').write_text('constexpr char kRig[] = R"rig(' + rig_xml() + ')rig";\n')
    flags = subprocess.check_output(['pkg-config', '--cflags', '--libs', 'gz-sim8',
                                     'gz-plugin2-register'], text=True).split()
    tmp = plugin.with_suffix('.tmp')
    subprocess.run(['g++', '-shared', '-fPIC', str(SOURCE), '-I', str(OUT),
                    '-o', str(tmp), *flags, '-std=c++17'], check=True)
    tmp.replace(plugin)
    return plugin


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'status', 'build'])
    action = parser.parse_args().action
    if action == 'build':
        print(build())
        return
    node = Node()
    scene = call(node, 'scene/info', Empty(), Scene)
    model = next((m for m in scene.model if m.name == NAME), None)
    if model is None or not any(link.name == 'camera_link' for link in model.link):
        raise SystemExit(f'No {NAME}/camera_link in Baylands. Start ./scripts/sim.sh first.')
    if action == 'start':
        topics = subprocess.check_output(['gz', 'topic', '-l'], text=True).splitlines()
        if not all(f'{PREFIX}/d435/{k}/image' in topics for k in ('left', 'right', 'depth')):
            request = EntityPlugin_V(entity=Entity(id=model.id, type=Entity.MODEL))
            request.plugins.add(name='StereoMount', filename=str(build()))
            call(node, 'entity/system/add', request)
            time.sleep(.6)
    print(f'Checking {NAME} (entity {model.id}) / camera_link')
    verify(name=NAME, timeout=10, prefix=PREFIX)


if __name__ == '__main__':
    main()
