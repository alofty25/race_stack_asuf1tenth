#!/usr/bin/env python3
"""Debug (ground truth): log GT pose/speed, adapter odom speed, localization estimate and collisions at ~40 Hz.
usage: reset_cycle_log.py THETA TX TY SECONDS OUT.npz"""
import math, sys, time
import numpy as np, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32
from tf_transformations import euler_from_quaternion
th, TX, TY, DUR, OUT = math.radians(float(sys.argv[1])), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
c, s = math.cos(th), math.sin(th); S = {'od': 0.0, 'est': (np.nan,)*3, 'col': -1}; rows = []
yaw = lambda q: euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
def gt(m):
    p = m.pose.pose.position
    rows.append((time.monotonic(), TX + c*p.x - s*p.y, TY + s*p.x + c*p.y, yaw(m.pose.pose.orientation) + th,
                 m.twist.twist.linear.x, S['od'], *S['est'], S['col']))
def od(m): S['od'] = m.twist.twist.linear.x
def est(m): S['est'] = (m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
def col(m): S['col'] = m.data
rclpy.init(); n = Node('reset_cycle_log')
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', gt, 50)
n.create_subscription(Odometry, '/odom', od, 50)
n.create_subscription(PoseStamped, '/car_state/pose', est, 50)
n.create_subscription(Int32, '/autodrive/roboracer_1/collision_count', col, 10)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR: rclpy.spin_once(n, timeout_sec=0.01)
np.save(OUT, np.array(rows)); print('saved', len(rows), 'rows')
