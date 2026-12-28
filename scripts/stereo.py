"""Attach a second PX4 SITL instance to a stereo X500 in running Baylands."""
import argparse
import os
from pathlib import Path
import subprocess
import time

from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node

from check_stereo import MODEL, ROOT, PX4, verify
from field import call

BASE = 'x500_d435_1'
BUILD = PX4 / 'build/px4_sitl_default'
WORK = ROOT / 'build/stereo_sitl'
PID = WORK / 'px4.pid'
LOG = WORK / 'px4.log'
SAVED = WORK / 'model.name'


def command(module, *args):
    return subprocess.run([BUILD / 'bin' / ('px4-' + module), '--instance', '1', *args],
                          capture_output=True, text=True, timeout=8)


def owned():
    if not PID.exists():
        return False
    proc = Path('/proc') / PID.read_text().strip()
    return (proc / 'cwd').resolve() == WORK and (proc / 'exe').resolve() == BUILD / 'bin/px4'


def scene(node):
    return {model.name: model for model in call(node, 'scene/info', Empty(), Scene).model}


def start(node, models, name):
    if owned():
        print('Stereo instance already running.')
        return
    if command('ver', 'all').returncode == 0:
        raise SystemExit('PX4 instance 1 is already occupied.')
    if 'x500_mono_cam_0' not in models:
        raise SystemExit('Start the original Baylands session with ./scripts/sim.sh first.')
    if name not in models:
        topics = subprocess.check_output(['gz', 'topic', '-l'], text=True).splitlines()
        if any(t.startswith('/d435/') for t in topics):
            raise SystemExit('Another D435 publisher is active.')
        # Harmonic may keep NavSat publishers alive after model deletion.
        # Never attach PX4 to a namespace still carrying stale positions.
        name = BASE
        suffix = 1
        while any(t.startswith(f'/world/baylands/model/{name}/') for t in topics):
            suffix += 1
            name = f'{BASE}_v{suffix}'
        WORK.mkdir(parents=True, exist_ok=True)
        SAVED.write_text(name)
        # Keep the new vehicle clear of the original takeoff point.
        pose = models['x500_mono_cam_0'].pose.position
        if pose.x**2 + (pose.y + 2)**2 < 1:
            raise SystemExit('Original drone is too close to the stereo spawn position.')
        request = EntityFactory(name=name, allow_renaming=False,
                                sdf=(ROOT / 'models' / MODEL / 'model.sdf').read_text())
        request.pose.position.y = -2.0
        request.pose.orientation.w = 1
        call(node, 'create', request)
        for _ in range(30):
            time.sleep(.2)
            if name in scene(node):
                break
        else:
            raise SystemExit('Stereo model did not spawn. Check Gazebo server output.')
    if not any(link.name == 'd435_link' for link in scene(node)[name].link):
        raise SystemExit('Unexpected model at the reserved stereo name.')
    WORK.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PX4_SYS_AUTOSTART='4010', PX4_GZ_WORLD='baylands',
               PX4_GZ_MODEL_NAME=name, PX4_GZ_STANDALONE='1', PX4_SIMULATOR='gz')
    for key in ('PX4_SIM_MODEL', 'PX4_HOME_LAT', 'PX4_HOME_LON', 'PX4_HOME_ALT',
                'PX4_SIM_SPEED_FACTOR', 'PX4_GZ_MODEL_POSE'):
        env.pop(key, None)
    with LOG.open('w') as log:
        proc = subprocess.Popen([BUILD / 'bin/px4', '-i', '1', '-d', '-w', WORK, BUILD / 'etc'],
                                cwd=WORK, env=env, stdin=subprocess.DEVNULL,
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    PID.write_text(str(proc.pid))
    for _ in range(60):
        time.sleep(.5)
        if proc.poll() is not None:
            break
        if 'Startup script returned successfully' in LOG.read_text(errors='replace'):
            return
    raise SystemExit(f'Check stereo PX4 startup in {LOG}')


def stop(node, models, name):
    if owned():
        state = command('commander', 'status')
        if state.returncode or 'Disarmed' not in state.stdout:
            raise SystemExit('Cannot confirm stereo vehicle is disarmed. Leaving it in place.')
        command('shutdown')
        for _ in range(40):
            if not owned():
                break
            time.sleep(.25)
    if owned() or command('ver', 'all').returncode == 0:
        raise SystemExit('Instance 1 is still active. Leaving the model in place.')
    if name in models and any(link.name == 'd435_link' for link in models[name].link):
        call(node, 'remove', Entity(id=models[name].id, type=Entity.MODEL))
    print('Stereo session stopped. Original X500 unchanged.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'status', 'stop'])
    action = parser.parse_args().action
    node = Node()
    models = scene(node)
    name = SAVED.read_text().strip() if SAVED.exists() else BASE
    if action == 'stop':
        return stop(node, models, name)
    if action == 'start':
        start(node, models, name)
        name = SAVED.read_text().strip()
    if not owned() or name not in scene(node):
        raise SystemExit('Stereo session is not active.')
    print(f'Baylands model: {name}')
    for module in ('gz_bridge', 'commander'):
        result = command(module, 'status')
        if module == 'commander':
            print(*result.stdout.splitlines()[:5], sep='\n')
        else:
            print('PX4 instance 1 Gazebo bridge:', 'active' if not result.returncode else 'inactive')
        if result.returncode:
            raise SystemExit(f'Check {LOG}')
    for topic, keys in [('vehicle_status', ('pre_flight_checks_pass:', 'failsafe:')),
                        ('vehicle_local_position', ('xy_valid:', 'heading_good_for_control:'))]:
        result = command('listener', topic, '-n', '1')
        for line in result.stdout.splitlines():
            if line.strip().startswith(keys):
                print(line.strip())
    verify(name=name, timeout=12)


if __name__ == '__main__':
    main()
