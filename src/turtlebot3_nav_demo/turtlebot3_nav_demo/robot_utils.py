"""Shared helpers for ROS 2 robot navigation nodes."""
import math
import os

from geometry_msgs.msg import Twist, TwistStamped


def sector_min(msg, start_deg, end_deg):
    """Closest valid range (m) of a LaserScan between start_deg and end_deg.
    0 deg = straight ahead, +ve = left (counter-clockwise), -ve = right."""
    best = math.inf
    for i, r in enumerate(msg.ranges):
        if not (msg.range_min < r < msg.range_max):
            continue  # skip inf / nan / 0 readings
        a = msg.angle_min + i * msg.angle_increment
        a = math.degrees(math.atan2(math.sin(a), math.cos(a)))  # -> (-180, 180]
        if start_deg <= a <= end_deg and r < best:
            best = r
    return best


def yaw_from_quat(q):
    """Heading (rad) from a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


class CmdVel:
    """Publishes velocity on /cmd_vel as TwistStamped (Jazzy) or Twist (Humble)."""

    def __init__(self, node, topic='/cmd_vel'):
        node.declare_parameter('use_stamped_cmd', os.environ.get('ROS_DISTRO', 'jazzy') != 'humble')
        self.node = node
        self.stamped = node.get_parameter('use_stamped_cmd').value
        self.pub = node.create_publisher(TwistStamped if self.stamped else Twist, topic, 10)

    def send(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist = t
            self.pub.publish(msg)
        else:
            self.pub.publish(t)

    def stop(self):
        self.send(0.0, 0.0)
