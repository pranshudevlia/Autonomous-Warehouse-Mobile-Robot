"""Conversions between the planar model and ROS message types."""
import math
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from .core import Pose


def retained_qos():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


def yaw_from_quaternion(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def pose_from_odom(msg):
    p = msg.pose.pose
    return Pose(p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
