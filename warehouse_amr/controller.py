"""ROS node: path + odometry -> velocity commands."""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from .core import WaypointFollower
from .ros_helpers import retained_qos, pose_from_odom


class Controller(Node):
    def __init__(self):
        super().__init__('warehouse_controller')
        self.follower = WaypointFollower()
        self.pose = None
        self.last_odom = 0.0
        self.state = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/controller_status', retained_qos())
        self.create_subscription(Path, '/planned_path', self.on_path, retained_qos())
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(0.05, self.tick)
        self.status('IDLE')

    def status(self, state):
        if state != self.state:
            self.state = state
            self.status_pub.publish(String(data=state))
            self.get_logger().info(state)

    def on_path(self, msg):
        self.follower.set_path([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        self.cmd_pub.publish(Twist())
        self.status('NAVIGATING' if msg.poses else 'NO PATH / STOPPED')

    def on_odom(self, msg):
        self.pose = pose_from_odom(msg)
        self.last_odom = time.monotonic()

    def tick(self):
        cmd = Twist()
        if self.pose is not None and time.monotonic()-self.last_odom < 0.5:
            v, w, arrived = self.follower.command(self.pose)
            cmd.linear.x, cmd.angular.z = v, w
            if arrived:
                self.status('ARRIVED')
            elif self.follower.points:
                self.status('NAVIGATING')
        elif self.follower.points:
            self.status('WAITING FOR ODOMETRY')
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
