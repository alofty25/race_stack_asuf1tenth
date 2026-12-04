#!/usr/bin/env python3
"""Pose jitter as the controller sees it: change of map->base_link between samples, minus the motion
odometry explains (odom->base_link change, rotated into the map). usage: pose_jitter.py [seconds]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from tf_transformations import euler_from_quaternion
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
def pose(t):
    q = t.transform.rotation
    return np.array([t.transform.translation.x, t.transform.translation.y, euler_from_quaternion([q.x, q.y, q.z, q.w])[2]])
rclpy.init(); n = Node('pose_jitter'); tf = Buffer(); TransformListener(tf, n); S = []
def poll():
    try:
        S.append((pose(tf.lookup_transform('map', 'base_link', Time())), pose(tf.lookup_transform('odom', 'base_link', Time()))))
    except Exception:
        pass
n.create_timer(0.025, poll)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR: rclpy.spin_once(n, timeout_sec=0.01)
r, ry = [], []
for (m0, o0), (m1, o1) in zip(S[:-1], S[1:]):
    do = o1[:2] - o0[:2]; c, s = math.cos(o0[2]), math.sin(o0[2])
    local = np.array([c * do[0] + s * do[1], -s * do[0] + c * do[1]])           # odom motion in car frame
    cm, sm = math.cos(m0[2]), math.sin(m0[2])
    pred = m0[:2] + np.array([cm * local[0] - sm * local[1], sm * local[0] + cm * local[1]])
    r.append(np.linalg.norm(m1[:2] - pred))
    dyaw = (m1[2] - m0[2]) - (o1[2] - o0[2]); ry.append(abs(math.degrees(math.atan2(math.sin(dyaw), math.cos(dyaw)))))
r, ry = np.array(r), np.array(ry)
print(f'map->base_link jitter beyond odometry ({len(r)} samples @40 Hz): position p50 {np.median(r)*100:.1f} cm, '
      f'p99 {np.percentile(r,99)*100:.1f} cm, max {r.max()*100:.0f} cm, jumps >0.3 m: {(r>0.3).sum()}, >1 m: {(r>1).sum()} | '
      f'heading p99 {np.percentile(ry,99):.1f} deg, max {ry.max():.0f} deg')
