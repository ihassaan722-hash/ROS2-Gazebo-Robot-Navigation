"""scan_inspector.py - prints the closest obstacle distance in the front, left
and right sectors of the LiDAR once per second. Useful for inspecting /scan data during navigation experiments."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from turtlebot3_nav_demo.robot_utils import sector_min


class ScanInspector(Node):
    def __init__(self):
        super().__init__('scan_inspector')
        self.last = None
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.create_timer(1.0, self.report)

    def cb(self, msg):
        self.last = msg

    def report(self):
        if self.last is None:
            self.get_logger().info('Waiting for /scan ...')
            return
        m = self.last
        self.get_logger().info(
            f'samples={len(m.ranges)} angle_min={m.angle_min:.2f} rad  '
            f'FRONT={sector_min(m, -30, 30):.2f} m  '
            f'LEFT={sector_min(m, 30, 90):.2f} m  '
            f'RIGHT={sector_min(m, -90, -30):.2f} m')


def main():
    rclpy.init()
    node = ScanInspector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
