#!/usr/bin/env python3
"""Kidnapped-robot test (debug use of ground truth + reset): measures absolute localization error
using a world->map calibration (from map_consistency.py rigid fit), triggers a simulator reset
(teleport to last checkpoint) and tracks how long localization takes to recover.
usage: kidnap_test.py THETA_DEG TX TY [before_s] [after_s]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from tf_transformations import euler_from_quaternion

th, TX, TY = math.radians(float(sys.argv[1])), float(sys.argv[2]), float(sys.argv[3])
BEFORE = float(sys.argv[4]) if len(sys.argv) > 4 else 10.0
AFTER = float(sys.argv[5]) if len(sys.argv) > 5 else 60.0
c, s = math.cos(th), math.sin(th)
def yaw(q): return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
rclpy.init(); n = Node('kidnap_test'); tf = Buffer(); TransformListener(tf, n)
gt = [None]; rows = []
def gt_cb(m):
    p = m.pose.pose.position
    gt[0] = (TX + c * p.x - s * p.y, TY + s * p.x + c * p.y, yaw(m.pose.pose.orientation) + th)
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', gt_cb, 50)
reset = n.create_publisher(Bool, '/autodrive/reset_command', 10)
def poll():
    if gt[0] is None: return
    try:
        t = tf.lookup_transform('map', 'base_link', Time())
    except Exception:
        return
    e = math.hypot(t.transform.translation.x - gt[0][0], t.transform.translation.y - gt[0][1])
    eh = abs(math.degrees(math.atan2(math.sin(yaw(t.transform.rotation) - gt[0][2]), math.cos(yaw(t.transform.rotation) - gt[0][2]))))
    rows.append((time.monotonic(), e, eh, gt[0][0], gt[0][1]))
n.create_timer(0.1, poll)
def spin(sec):
    t_end = time.monotonic() + sec
    while time.monotonic() < t_end: rclpy.spin_once(n, timeout_sec=0.01)
spin(BEFORE)
pre = np.array(rows)
print(f'before reset: abs error median {np.median(pre[:,1]):.2f} m, heading {np.median(pre[:,2]):.1f} deg')
t_reset = time.monotonic()
for v in (True, True, True, False, False, False):
    reset.publish(Bool(data=v)); spin(0.2)
spin(AFTER)
R = np.array(rows); post = R[R[:, 0] > t_reset + 1.5]
jump = math.hypot(post[0, 3] - pre[-1, 3], post[0, 4] - pre[-1, 4])
print(f'reset teleported the car {jump:.2f} m')
for sec in (1, 2, 5, 10, 20, 30, 45, 60):
    w = post[(post[:, 0] - t_reset >= sec - 0.5) & (post[:, 0] - t_reset < sec + 0.5)]
    if len(w): print(f'  t+{sec:2d}s: abs error {w[:,1].mean():5.2f} m, heading {w[:,2].mean():5.1f} deg')
rec = post[post[:, 1] < max(0.3, np.median(pre[:, 1]) * 1.5)]
print(f'recovered (error back under {max(0.3, np.median(pre[:,1])*1.5):.2f} m): ' + (f'after {rec[0,0]-t_reset:.1f} s' if len(rec) else f'NO, not within {AFTER:.0f} s'))
