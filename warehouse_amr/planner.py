"""ROS node: station request + odometry -> A* path and static occupancy map."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from .core import warehouse_grid, STATIONS, RESOLUTION, astar, world_cell, cell_center
from .ros_helpers import retained_qos, pose_from_odom


class Planner(Node):
    def __init__(self):
        super().__init__('warehouse_planner')
        self.grid = warehouse_grid()
        self.pose = None
        self.pending = None
        self.path_pub = self.create_publisher(Path, '/planned_path', retained_qos())
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', retained_qos())
        self.status_pub = self.create_publisher(String, '/planner_status', retained_qos())
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/goal_station', self.on_goal, 10)
        self.publish_map()
        self.status('READY: select a station')

    def status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = RESOLUTION
        msg.info.width = self.grid.shape[1]
        msg.info.height = self.grid.shape[0]
        msg.info.origin.orientation.w = 1.0
        msg.data = self.grid.ravel().tolist()
        self.map_pub.publish(msg)

    def on_odom(self, msg):
        self.pose = pose_from_odom(msg)
        if self.pending is not None:
            station, self.pending = self.pending, None
            self.plan(station)

    def on_goal(self, msg):
        station = msg.data.strip().upper()
        if station not in STATIONS:
            self.status('Unknown station: ' + station)
            return
        if self.pose is None:
            self.pending = station
            self.status('Waiting for odometry')
            return
        self.plan(station)

    def plan(self, station):
        cells = astar(self.grid, world_cell(self.pose.x, self.pose.y), STATIONS[station])
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for cell in cells:
            waypoint = PoseStamped()
            waypoint.header = path.header
            waypoint.pose.position.x, waypoint.pose.position.y = cell_center(cell)
            waypoint.pose.orientation.w = 1.0
            path.poses.append(waypoint)
        self.path_pub.publish(path)  # empty path also cancels controller
        self.status(f'{station}: {max(0,len(cells)-1)} m grid route' if cells else 'NO ROUTE')


def main(args=None):
    rclpy.init(args=args)
    node = Planner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
