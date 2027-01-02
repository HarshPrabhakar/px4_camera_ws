"""Read-only filter of simulated world object measurements."""
import argparse
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from px4_camera_interfaces.msg import FilteredObject, FilteredObjectArray, WorldObjectArray
from .position_filter import Config, FilterBank

INPUT = '/localization/objects/world'
OUTPUT = '/localization/objects/filtered'


def describe(obj):
    tag = f'#{obj.track_id} {obj.label}'
    if obj.state == FilteredObject.LOST:
        return tag + ' LOST'
    status = 'MEASURED' if obj.state == FilteredObject.MEASURED else 'PREDICTED'
    p = obj.position
    text = (f'{tag} {status} ENU=({p.x:.2f},{p.y:.2f},{p.z:.2f}) m '
            f'age={obj.measurement_age_ms:.0f} ms sigma={obj.position_covariance[0]**.5:.3f} m')
    if obj.velocity_valid:
        v = obj.velocity
        text += f' V=({v.x:.2f},{v.y:.2f},{v.z:.2f}) speed={obj.speed_mps:.2f} m/s'
    if obj.heading_valid:
        text += f' heading={obj.heading_deg:.1f} deg'
    return text + (' outlier rejected' if obj.outlier_rejected else '')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--measurement-std', type=float, default=Config.measurement_std,
                        help='Position measurement standard deviation in metres')
    parser.add_argument('--process-noise', type=float, default=Config.process_noise,
                        help='Acceleration noise spectral density in m^2/s^3')
    parser.add_argument('--max-age', type=float, default=Config.max_age,
                        help='Maximum prediction interval in simulation seconds')
    parser.add_argument('--gate', type=float, default=Config.gate,
                        help='Squared innovation distance limit')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    try:
        bank = FilterBank(Config(**vars(args)))
    except ValueError as exc:
        parser.error(str(exc))
    rclpy.init()
    node = rclpy.create_node('x500_position_filter')
    pub = node.create_publisher(FilteredObjectArray, OUTPUT, QOS)
    last = time.monotonic()
    logged = 0.

    def receive(msg):
        nonlocal last, logged
        try:
            result = bank.update(msg)
        except ValueError as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=3.)
            return
        if result is None:
            return
        pub.publish(result)
        last = time.monotonic()
        if last-logged >= 1:
            logged = last
            rows = [describe(o) for o in result.objects]
            node.get_logger().info(' | '.join(rows) or ('no tracks' if result.enabled else 'AI off'))

    def watchdog():
        if time.monotonic()-last > 2.:
            lost = bank.timeout()
            if lost:
                pub.publish(lost)
            node.get_logger().warning(f'No fresh {INPUT} frames', throttle_duration_sec=5.)

    node.create_subscription(WorldObjectArray, INPUT, receive, QOS)
    node.create_timer(.1, watchdog)
    node.get_logger().info(f'{INPUT} -> {OUTPUT}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
