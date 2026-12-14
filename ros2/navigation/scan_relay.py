"""Relay complete LiDAR scans after the mounting transform is available."""


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node("scan_relay")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    publisher = node.create_publisher(LaserScan, "/scan", 5)

    def relay_scan(scan):
        try:
            # RF2O reads this transform when its first scan arrives.
            buffer.lookup_transform("base_link", scan.header.frame_id, Time())
        except TransformException:
            node.get_logger().warn("Waiting for the mounting transform before publishing /scan",
                                   throttle_duration_sec=5.0)
            return
        publisher.publish(scan)

    node.create_subscription(LaserScan, "/scan_raw", relay_scan, qos_profile_sensor_data)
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
