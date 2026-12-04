#!/usr/bin/env python3
"""PRACTICE / OFFLINE ONLY (reads restricted ground truth): seed SynPF with the true pose via
/initialpose, e.g. right after a reset it got wrong, so it can learn that checkpoint. The learned
checkpoint file (~/.ros/synpf_checkpoints_<map>.json) is what you take into a race.
usage: teach_pose.py THETA_DEG TX TY   (world->map calibration from map_consistency.py)
  compete: 90.47 2.64 -0.95     practice: 91.01 3.25 -0.91"""
import math, sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf_transformations import euler_from_quaternion

th, TX, TY = math.radians(float(sys.argv[1])), float(sys.argv[2]), float(sys.argv[3])
rclpy.init(); n = Node('teach_pose'); g = [None]
def cb(m):
    q = m.pose.pose.orientation; p = m.pose.pose.position
    g[0] = (TX + math.cos(th) * p.x - math.sin(th) * p.y, TY + math.sin(th) * p.x + math.cos(th) * p.y,
            euler_from_quaternion([q.x, q.y, q.z, q.w])[2] + th)
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', cb, 10)
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
t0 = time.monotonic()
while g[0] is None and time.monotonic() - t0 < 5: rclpy.spin_once(n, timeout_sec=0.05)
x, y, yaw = g[0]
m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
m.pose.pose.position.x, m.pose.pose.position.y = x, y
m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
for _ in range(3):
    pub.publish(m); rclpy.spin_once(n, timeout_sec=0.1)
print(f'/initialpose sent: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)')
