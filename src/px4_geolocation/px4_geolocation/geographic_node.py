"""Read-only simulated geographic estimates from Baylands ENU object messages."""
import argparse
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from px4_camera_interfaces.msg import GeographicObjectArray, WorldObjectArray
from .geographic import Geographic
from .world_geometry import baylands_origin

INPUT = '/localization/objects/world'
OUTPUT = '/localization/objects/geographic'


def display(obj, precision):
    label = f'#{obj.track_id} {obj.label}'
    if not obj.valid:
        return label + ' invalid'
    return (f'{label} lat={obj.latitude_deg:.{precision}f} lon={obj.longitude_deg:.{precision}f} '
            f'h={obj.altitude_ellipsoid_m:.3f} m')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4', type=Path, default=os.getenv('PX4_DIR', Path.home()/'src/PX4-Autopilot'))
    parser.add_argument('--precision', type=int, choices=range(11), default=7,
                        help='Decimal places for displayed degrees only')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    origin = baylands_origin(args.px4)
    converter = Geographic(origin)
    rclpy.init()
    node = rclpy.create_node('x500_geographic_objects')
    pub = node.create_publisher(GeographicObjectArray, OUTPUT, QOS)
    node.get_logger().info(f'{OUTPUT} simulated WGS84 origin (lat, lon, height m)={origin}')
    last_log = 0.
    last_input = time.monotonic()

    def receive(frame):
        nonlocal last_log, last_input
        try:
            out = converter.convert(frame)
        except ValueError as error:
            node.get_logger().warning(str(error), throttle_duration_sec=5.)
            return
        pub.publish(out)
        last_input = time.monotonic()
        if last_input-last_log >= 1:
            last_log = last_input
            values = [display(o, args.precision) for o in out.objects]
            status = ' | '.join(values) or ('no tracks' if out.enabled else 'AI off')
            node.get_logger().info(f'SIMULATED WGS84 ellipsoidal height | {status}')

    def monitor():
        if time.monotonic()-last_input > 5:
            node.get_logger().warning(f'Waiting for {INPUT}', throttle_duration_sec=5.)

    node.create_subscription(WorldObjectArray, INPUT, receive, QOS)
    node.create_timer(2., monitor)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
