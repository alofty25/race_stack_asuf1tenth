#!/usr/bin/env python3
"""Debug (ground truth): log where collisions happen, in the map frame, with the localization error at that moment.
usage: collision_spots.py THETA_DEG TX TY SECONDS"""
import math, sys, time, collections
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32
from tf_transformations import euler_from_quaternion
th, TX, TY, DUR = math.radians(float(sys.argv[1])), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
c, s = math.cos(th), math.sin(th)
rclpy.init(); n = Node('collision_spots'); S = {'hist': collections.deque(maxlen=200), 'col': None}
def gt(m):
    p = m.pose.pose.position; q = m.pose.pose.orientation
    S['gt'] = (TX + c*p.x - s*p.y, TY + s*p.x + c*p.y, math.degrees(euler_from_quaternion([q.x,q.y,q.z,q.w])[2] + th))
    S['hist'].append((time.monotonic(), S['gt']))
def est(m): S['est'] = (m.pose.position.x, m.pose.position.y)
def col(m):
    if S['col'] is not None and m.data > S['col'] and 'gt' in S:
        old = [g for t, g in S['hist'] if time.monotonic() - t > 0.3]  # pose just before the reset
        g = old[-1] if old else S['gt']; e = S.get('est', (float('nan'),)*2)
        print(f"collision #{m.data} at t={time.monotonic()-t0:5.1f}s  map ({g[0]:.2f}, {g[1]:.2f}, {g[2]:.0f} deg)  "
              f"loc error {math.hypot(e[0]-g[0], e[1]-g[1]):.2f} m", flush=True)
    S['col'] = m.data
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', gt, 20)
n.create_subscription(PoseStamped, '/car_state/pose', est, 20)
n.create_subscription(Int32, '/autodrive/roboracer_1/collision_count', col, 10)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR: rclpy.spin_once(n, timeout_sec=0.02)
