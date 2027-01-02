"""Start only the configured perception processes, never the vehicle."""
import os
from pathlib import Path
import subprocess
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
import rclpy
import yaml

from px4_geolocation.stack import plan

ROOT = Path(__file__).resolve().parents[1]


def preflight(cfg, jobs):
    if not cfg['headless'] and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        raise RuntimeError('No desktop display. Use headless:=true')
    if cfg['mode'] != 'replay':
        topic = '/world/baylands/model/x500_mono_cam_0/link/camera_link/sensor/camera/image'
        if topic not in subprocess.check_output(['gz', 'topic', '-l'], timeout=10, text=True).splitlines():
            raise RuntimeError('Baylands X500 camera missing. Start scripts/sim.sh and wait for Gazebo.')
    owned = {'/camera/rgb/camera_info', '/localization/objects/camera', '/localization/objects/world',
             '/localization/objects/geographic', '/localization/objects/filtered', '/localization/health'}
    if 'people' in jobs:
        owned.add('/perception/people')
    for job, topic in [('rgb', '/camera/image_raw'), ('depth', '/camera/depth/image_raw'),
                       ('pose', '/localization/drone_pose'), ('detector', '/perception/tracks')]:
        if job in jobs:
            owned.add(topic)
    # Use a separate context so ROS launch retains its own signal handlers.
    ctx = rclpy.context.Context()
    ctx.init(args=[])
    node = rclpy.create_node('geolocation_preflight', context=ctx)
    try:
        time.sleep(1.)
        if 'agent' in jobs and node.count_publishers('/fmu/out/vehicle_attitude'):
            raise RuntimeError('PX4 telemetry already present. Use agent:=false to reuse your agent.')
        duplicates = sorted(t for t in owned if node.count_publishers(t))
        if duplicates:
            raise RuntimeError(f'Existing publishers on {duplicates}. Stop duplicates or use mode:=console.')
        if cfg['mode'] == 'console' and not all(node.count_publishers(t) for t in
                                                ('/camera/image_raw', '/perception/tracks')):
            raise RuntimeError('Start the console RGB viewer and detector with tracking first.')
    finally:
        node.destroy_node()
        ctx.shutdown()


def start(context):
    cfg = yaml.safe_load(Path(LaunchConfiguration('config').perform(context)).read_text())
    for key in ('mode', 'headless', 'agent'):
        value = LaunchConfiguration(key).perform(context)
        if value != 'config':
            cfg[key] = yaml.safe_load(value)
    jobs = plan(cfg)
    if LaunchConfiguration('perception').perform(context) == 'true':
        jobs['people'] = ['perception.sh']
    preflight(cfg, jobs)
    commands = {k: [str(ROOT/'scripts'/v[0]), *v[1:]] for k, v in jobs.items()}
    if 'rgb' in jobs:
        # Give launch direct ownership of the viewer so SIGINT reaches Python.
        commands['rgb'] = ['/bin/bash', '-c',
                           'source scripts/camera_env.sh && exec /usr/bin/python3 -m px4_camera.viewer "$@"',
                           'viewer', *jobs['rgb'][1:]]
    commands['health'] = ['/usr/bin/python3', '-m', 'px4_geolocation.stack', str(cfg['stale_seconds']), cfg['mode']]
    return [ExecuteProcess(cmd=cmd, cwd=str(ROOT), name=name, output='screen',
                           sigterm_timeout='7', sigkill_timeout='4',
                           on_exit=[Shutdown(reason=f'{name} stopped, closing this stack')])
            for name, cmd in commands.items()]


def generate_launch_description():
    args = [DeclareLaunchArgument('config', default_value=str(ROOT/'config/geolocation.yaml'))]
    args.append(DeclareLaunchArgument('perception', default_value='true', choices=['true', 'false'],
                                      description='Publish read-only matched person observations'))
    for key, choices in [('mode', ['live', 'console', 'replay']),
                         ('headless', ['true', 'false']), ('agent', ['true', 'false'])]:
        args.append(DeclareLaunchArgument(key, default_value='config', choices=['config', *choices]))
    return LaunchDescription([*args, OpaqueFunction(function=start)])
