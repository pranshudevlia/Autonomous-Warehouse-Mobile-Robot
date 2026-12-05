"""ROS node: interactive station selector and live topic visualizer."""
import time
import numpy as np
import matplotlib.pyplot as plt
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from std_msgs.msg import String
from .ros_helpers import retained_qos, pose_from_odom
from .visualization import WarehouseView


class Gui(Node):
    def __init__(self):
        super().__init__('warehouse_gui')
        self.pose=None
        self.plan_status='Waiting for planner'
        self.control_status='IDLE'
        self.goal_pub=self.create_publisher(String,'/goal_station',10)
        self.view=WarehouseView(self.send_goal)
        self.create_subscription(Odometry,'/odom',self.on_odom,10)
        self.create_subscription(Path,'/planned_path',self.on_path,retained_qos())
        self.create_subscription(OccupancyGrid,'/map',self.on_map,retained_qos())
        self.create_subscription(String,'/planner_status',self.on_plan_status,retained_qos())
        self.create_subscription(String,'/controller_status',self.on_control_status,retained_qos())
        self.timer=self.view.fig.canvas.new_timer(interval=50)
        self.timer.add_callback(self.refresh)
        self.timer.start()

    def send_goal(self, station):
        if self.goal_pub.get_subscription_count()==0:
            self.plan_status='Planner not connected yet; try again shortly'
            return
        self.goal_pub.publish(String(data=station))

    def on_odom(self,msg):
        self.pose=pose_from_odom(msg)

    def on_path(self,msg):
        self.view.set_path([(p.pose.position.x,p.pose.position.y) for p in msg.poses])

    def on_map(self,msg):
        self.view.set_grid(np.asarray(msg.data).reshape(msg.info.height,msg.info.width))

    def on_plan_status(self,msg):
        self.plan_status=msg.data

    def on_control_status(self,msg):
        self.control_status=msg.data

    def refresh(self):
        if not rclpy.ok():
            plt.close(self.view.fig)
            return False
        # Drain callbacks without blocking the Matplotlib GUI event loop.
        for _ in range(12):
            rclpy.spin_once(self,timeout_sec=0.0)
        detail='Waiting for /odom' if self.pose is None else f'Position: ({self.pose.x:.2f}, {self.pose.y:.2f}) m | heading: {self.pose.yaw:.2f} rad'
        self.view.update(self.pose,self.control_status+' | '+self.plan_status,detail)
        return True


def main(args=None):
    rclpy.init(args=args)
    node=Gui()
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        node.timer.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
