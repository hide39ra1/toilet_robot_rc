"""Remove the 150-degree sector centered on the back of the vehicle."""

import math


REAR_HALF_ANGLE = math.radians(75)


def is_rear_beam(angle_in_base):
    return abs(math.remainder(angle_in_base - math.pi, math.tau)) <= REAR_HALF_ANGLE + 1e-6


def mask_rear_ranges(ranges, angle_min, angle_increment, laser_yaw):
    """Keep the LaserScan beam indices and mark excluded ranges invalid."""
    filtered = list(ranges)
    for index in range(len(filtered)):
        beam = angle_min + index * angle_increment
        if is_rear_beam(beam + laser_yaw):
            filtered[index] = math.nan
    return filtered


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node("rear_scan_filter")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    publisher = node.create_publisher(LaserScan, "/scan", 5)

    def publish_filtered(scan):
        try:
            rotation = buffer.lookup_transform("base_link", scan.header.frame_id, Time()).transform.rotation
        except TransformException:
            node.get_logger().warn("Waiting for the mounting transform before publishing /scan",
                                   throttle_duration_sec=5.0)
            return
        yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                         1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
        scan.ranges = mask_rear_ranges(scan.ranges, scan.angle_min, scan.angle_increment, yaw)
        publisher.publish(scan)

    node.create_subscription(LaserScan, "/scan_raw", publish_filtered, qos_profile_sensor_data)
    node.get_logger().info("Masking 150 degrees centered on the vehicle's rear axis")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
