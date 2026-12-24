"""obstacle_avoider.py - Reference reactive obstacle avoidance controller for TurtleBot3.

Subscribes : /scan  (sensor_msgs/LaserScan)
             /odom  (nav_msgs/Odometry)          -> distance travelled metric
Publishes  : /cmd_vel            (geometry_msgs/TwistStamped on Jazzy, Twist on Humble)
             /robot/state        (std_msgs/String)   FORWARD | TURN_LEFT | TURN_RIGHT | STOP
             /robot/safety_zone  (visualization_msgs/Marker)  shown in RViz

The baseline below is deliberately simple. This demonstrates reactive motion; it does not plan a complete route.
"""
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from turtlebot3_nav_demo.robot_utils import sector_min


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('obstacle_avoider')

        # ---------------- tunable parameters (independent variables) ----------
        self.declare_parameter('safe_distance', 0.50)   # m
        self.declare_parameter('stop_distance', 0.20)   # m  emergency stop
        self.declare_parameter('linear_speed', 0.15)    # m/s (TB3 burger max 0.22)
        self.declare_parameter('angular_speed', 0.80)   # rad/s
        self.declare_parameter('front_half_angle', 30.0)  # deg
        # TurtleBot3 on Jazzy (Gazebo Harmonic bridge) expects TwistStamped on /cmd_vel
        self.declare_parameter('use_stamped_cmd', os.environ.get('ROS_DISTRO', 'jazzy') != 'humble')
        self.stamped = self.get_parameter('use_stamped_cmd').value

        # ---------------- publishers / subscribers ----------------------------
        self.cmd_pub = self.create_publisher(
            TwistStamped if self.stamped else Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/robot/state', 10)
        self.marker_pub = self.create_publisher(Marker, '/robot/safety_zone', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        # ---------------- metrics (dependent variables) -----------------------
        self.state = 'STOP'
        self.last_xy = None
        self.distance_travelled = 0.0
        self.min_clearance = math.inf
        self.state_changes = 0
        self.near_collisions = 0     # times front < stop_distance
        self.start_time = self.get_clock().now()
        self.create_timer(5.0, self.print_metrics)

        self.get_logger().info('Obstacle avoider started')

    # ------------------------------------------------------------------ odom
    def odom_cb(self, msg):
        p = msg.pose.pose.position
        if self.last_xy is not None:
            self.distance_travelled += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)

    # ------------------------------------------------------------------ scan
    def scan_cb(self, msg):
        safe = self.get_parameter('safe_distance').value
        stop = self.get_parameter('stop_distance').value
        v = self.get_parameter('linear_speed').value
        w = self.get_parameter('angular_speed').value
        fa = self.get_parameter('front_half_angle').value

        front = sector_min(msg, -fa, fa)
        left = sector_min(msg, fa, 90.0)
        right = sector_min(msg, -90.0, -fa)
        self.min_clearance = min(self.min_clearance, front, left, right)

        cmd = Twist()
        if front < stop:
            new_state = 'STOP'                       # too close: rotate in place only
            cmd.angular.z = w if left > right else -w
            self.near_collisions += 1
        elif front < safe:
            # obstacle ahead: turn toward the side with more free space
            new_state = 'TURN_LEFT' if left > right else 'TURN_RIGHT'
            cmd.angular.z = w if new_state == 'TURN_LEFT' else -w
        else:
            new_state = 'FORWARD'
            cmd.linear.x = v

        if new_state != self.state:
            self.state_changes += 1
            self.get_logger().info(
                f'[{new_state}] front={front:.2f} m  left={left:.2f} m  right={right:.2f} m')
        self.state = new_state

        self.send_cmd(cmd)
        self.state_pub.publish(String(data=self.state))
        self.publish_marker(msg, safe)

    # ------------------------------------------------------------------ rviz
    def publish_marker(self, scan, radius):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = scan.header.stamp
        m.ns = 'safety_zone'
        m.id = 0
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 2.0 * radius
        m.scale.z = 0.02
        if self.state == 'FORWARD':
            m.color.r, m.color.g, m.color.b = 0.1, 0.8, 0.1   # green
        elif self.state == 'STOP':
            m.color.r, m.color.g, m.color.b = 0.9, 0.1, 0.1   # red
        else:
            m.color.r, m.color.g, m.color.b = 1.0, 0.6, 0.0   # orange
        m.color.a = 0.35
        self.marker_pub.publish(m)

    # ------------------------------------------------------------------ metrics
    def print_metrics(self):
        t = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        self.get_logger().info(
            f'METRICS t={t:.0f}s  dist={self.distance_travelled:.2f} m  '
            f'min_clearance={self.min_clearance:.2f} m  '
            f'state_changes={self.state_changes}  near_collisions={self.near_collisions}')

    def send_cmd(self, twist):
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist = twist
            self.cmd_pub.publish(msg)
        else:
            self.cmd_pub.publish(twist)

    def stop_robot(self):
        self.send_cmd(Twist())


def main():
    rclpy.init()
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()          # safety: always leave the robot stopped
        node.print_metrics()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
