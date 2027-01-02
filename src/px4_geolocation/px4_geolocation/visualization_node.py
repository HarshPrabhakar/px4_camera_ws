"""Render read-only ROS telemetry for RViz, independent of detector and controls."""
import argparse
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from visualization_msgs.msg import MarkerArray
from px4_camera_interfaces.msg import DronePose, FilteredObjectArray
from .camera_geometry import load_rig
from .markers import Tracks, Layer, airframe
from .world_geometry import calibration

PREFIX = '/localization/'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rig', type=Path, required=True)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    px4 = Path(os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot'))
    origin, mount = calibration(px4, args.rig)
    rgb = load_rig(px4, args.rig)['rgb']
    rclpy.init()
    node = rclpy.create_node('x500_visualization')
    paths = Tracks()
    layers = {k: (Layer(), node.create_publisher(MarkerArray, PREFIX+k, 5))
              for k in ('markers', 'trajectories', 'airframe')}
    diagnostics = node.create_publisher(DiagnosticArray, PREFIX+'diagnostics', 2)
    last = {}
    status = {}

    def send(key, header, items):
        layer, pub = layers[key]
        pub.publish(layer.update(header, items))

    def on_tracks(msg):
        try:
            objects, trails = paths.render(msg)
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=3.)
            return
        send('markers', msg.header, objects)
        send('trajectories', msg.header, trails)
        last['tracks'] = time.monotonic()
        status['tracks'] = ('stale' if msg.stream_stale else 'AI off' if not msg.enabled
                            else f'{len(paths.history)} active')

    def on_pose(msg):
        try:
            items = airframe(msg, origin, mount, rgb)
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=3.)
            return
        send('airframe', items[0].header, items)
        last['pose'] = time.monotonic()
        status['pose'] = 'live'

    def health():
        for k in ('tracks', 'pose'):
            if time.monotonic()-last.get(k, -10.) >= 2:
                status[k] = 'waiting'
                if k == 'tracks':
                    paths.history.clear()
        warn = any(v in ('stale', 'waiting') for v in status.values())
        info = DiagnosticStatus(name='X500 visualization', hardware_id='SITL',
                                level=DiagnosticStatus.WARN if warn else DiagnosticStatus.OK,
                                message=f"Pose {status['pose']} / Tracks {status['tracks']}")
        info.values = [KeyValue(key=k, value=v) for k, v in status.items()]
        msg = DiagnosticArray(status=[info])
        msg.header.stamp = node.get_clock().now().to_msg()
        diagnostics.publish(msg)

    node.create_subscription(FilteredObjectArray, PREFIX+'objects/filtered', on_tracks, QOS)
    node.create_subscription(DronePose, PREFIX+'drone_pose', on_pose, QOS)
    node.create_timer(1., health)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
