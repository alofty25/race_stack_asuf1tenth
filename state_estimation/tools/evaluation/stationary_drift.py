#!/usr/bin/env python3
"""Stationary drift test: with the car standing still, how much does the localization estimate
(map->base_link) wander? Ground truth confirms the car is really still.
usage: stationary_drift.py [seconds]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
from tf_transformations import euler_from_quaternion

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
def yaw(q): return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
rclpy.init(); n = Node('stationary_drift'); tf = Buffer(); TransformListener(tf, n)
G, B, O = [], [], []
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: G.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 50)
n.create_subscription(Odometry, '/odom', lambda m: O.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 50)
def poll():
    try:
        t = tf.lookup_transform('map', 'base_link', Time())
        B.append((time.monotonic(), t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation)))
    except Exception:
        pass
n.create_timer(0.05, poll)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.01)
G, B, O = map(np.array, (G, B, O))
def spread(a, name):
    dx = a[:, 1] - a[0, 1]; dy = a[:, 2] - a[0, 2]; d = np.hypot(dx, dy)
    dh = np.degrees(np.unwrap(a[:, 3]) - a[0, 3])
    print(f'  {name:26s} max displacement {d.max()*100:7.1f} cm, final {d[-1]*100:7.1f} cm, std {np.std(d)*100:6.1f} cm | heading range {np.ptp(dh):6.2f} deg')
print(f'stationary drift over {DUR:.0f} s:')
spread(G, 'ground truth (should be 0)')
spread(O, 'wheel odom (odom->base_link)')
spread(B, 'localization (map->base_link)')
# per-second jitter of the estimate
if len(B) > 40:
    j = np.hypot(np.diff(B[::20, 1]), np.diff(B[::20, 2]))
    print(f'  localization 1 s step: median {np.median(j)*100:.1f} cm, max {j.max()*100:.1f} cm')
