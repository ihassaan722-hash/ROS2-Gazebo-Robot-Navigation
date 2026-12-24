"""goal_navigator.py - Reference go-to-goal controller for a TurtleBot3 navigation demonstration.

It drives to the current goal using odometry only:
  * optional externally published goals on /mission/current_goal
  * or a goal you click in RViz with the "2D Goal Pose" tool (/goal_pose)

WARNING: it IGNORES /scan, so it drives straight into pillars.
This is a baseline demonstration and does not avoid obstacles.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from turtlebot3_nav_demo.robot_utils import CmdVel, yaw_from_quat, wrap


class GoalNavigator(Node):
    def __init__(self):
        super().__init__('goal_navigator')
        self.declare_parameter('linear_speed', 0.18)     # m/s
        self.declare_parameter('max_angular', 1.5)       # rad/s
        self.declare_parameter('heading_gain', 2.0)      # P-gain on heading error
        self.declare_parameter('goal_tolerance', 0.12)   # m

        self.cmd = CmdVel(self)
        self.state_pub = self.create_publisher(String, '/robot/state', 10)
        self.marker_pub = self.create_publisher(Marker, '/navigator/intent', 10)

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)            # RViz click
        self.create_subscription(PoseStamped, '/mission/current_goal', self.goal_cb, 10)  # optional external goal
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)

        self.pose = None      # (x, y, yaw) in odom frame
        self.goal = None      # (x, y)     in odom frame
        self.scan = None      # latest LaserScan (UNUSED in the starter!)
        self.state = 'IDLE'
        self.create_timer(0.1, self.control)   # 10 Hz control loop
        self.get_logger().info('Goal navigator started - waiting for a goal')

    def odom_cb(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def goal_cb(self, msg):
        g = (msg.pose.position.x, msg.pose.position.y)
        if self.goal is None or math.dist(g, self.goal) > 0.01:
            self.get_logger().info(f'New goal: x={g[0]:.2f} y={g[1]:.2f}')
        self.goal = g

    def scan_cb(self, msg):
        self.scan = msg

    def control(self):
        if self.pose is None or self.goal is None:
            self.cmd.stop()
            return
        x, y, yaw = self.pose
        dx, dy = self.goal[0] - x, self.goal[1] - y
        dist = math.hypot(dx, dy)
        err = wrap(math.atan2(dy, dx) - yaw)

        k = self.get_parameter('heading_gain').value
        w_max = self.get_parameter('max_angular').value
        v_max = self.get_parameter('linear_speed').value

        if dist < self.get_parameter('goal_tolerance').value:
            v, w, state = 0.0, 0.0, 'AT_GOAL'
        else:
            w = max(-w_max, min(w_max, k * err))
            v = v_max if abs(err) < 0.5 else 0.0      # turn on the spot first
            state = 'GO_TO_GOAL' if v > 0 else 'ALIGN'

        # ------------------------------------------------------------------
        # NOTE: /scan is deliberately not used for avoidance in this baseline.
        # Ideas: blend avoidance and goal-seeking, Bug-2 wall following,
        # potential fields, speed scaled by clearance, escape when stuck ...
        # ------------------------------------------------------------------

        if state != self.state:
            self.get_logger().info(f'[{state}] dist={dist:.2f} m  heading_err={math.degrees(err):.0f} deg')
        self.state = state
        self.cmd.send(v, w)
        self.state_pub.publish(String(data=state))
        self.publish_intent(x, y)

    def publish_intent(self, x, y):
        """Dashed line robot -> goal, to visualize intended motion in RViz."""
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'intent', 0, Marker.LINE_LIST, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.02
        m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.6, 1.0, 0.9
        gx, gy = self.goal
        n = 10
        for i in range(0, n, 2):
            m.points.append(Point(x=x + (gx - x) * i / n, y=y + (gy - y) * i / n, z=0.05))
            m.points.append(Point(x=x + (gx - x) * (i + 1) / n, y=y + (gy - y) * (i + 1) / n, z=0.05))
        self.marker_pub.publish(m)


def main():
    rclpy.init()
    node = GoalNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
