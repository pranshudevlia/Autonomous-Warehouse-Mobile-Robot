"""ROS node: velocity commands -> simulated differential-drive odometry."""
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from .core import warehouse_grid, home_pose, integrate


class Simulator(Node):
    def __init__(self):
        super().__init__('warehouse_simulator')
        self.grid = warehouse_grid()
        self.pose = home_pose()
        self.v = self.w = 0.0
        self.last_cmd = 0.0
        self.last_tick = time.monotonic()
        self.blocked = False
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.05, self.tick)

    def on_cmd(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.v = max(-1.4, min(1.4, msg.linear.x))
            self.w = max(-2.0, min(2.0, msg.angular.z))
            self.last_cmd = time.monotonic()

    def tick(self):
        now = time.monotonic()
        dt = min(0.1, now-self.last_tick)
        self.last_tick = now
        v, w = (self.v, self.w) if now-self.last_cmd < 0.5 else (0.0, 0.0)
        self.pose, blocked = integrate(self.grid, self.pose, v, w, dt)
        if blocked and not self.blocked:
            self.get_logger().warning('Collision guard: movement stopped')
        self.blocked = blocked
        msg = Odometry()
        # Ideal simulation: odometry and map coordinates coincide; no TF tree.
        msg.header.frame_id = 'map'
        msg.child_frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose.x, self.pose.y
        msg.pose.pose.orientation.z = math.sin(self.pose.yaw/2)
        msg.pose.pose.orientation.w = math.cos(self.pose.yaw/2)
        msg.twist.twist.linear.x = 0.0 if blocked else v
        msg.twist.twist.angular.z = 0.0 if blocked else w
        self.odom_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Simulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
