#!/usr/bin/env python3
"""Focused wheel-odometry check (debug use of ground truth).
Compares, over teleport-free segments: GT path length, adapter /odom path length (pose integration),
and distance from raw encoder angles * wheel_radius. Also looks at encoder message bunching.
usage: odom_check.py [seconds] [wheel_radius]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
R = float(sys.argv[2]) if len(sys.argv) > 2 else 0.059
rclpy.init(); n = Node('odom_check')
G, A, EL, ER = [], [], [], []
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: G.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)), 50)
n.create_subscription(Odometry, '/odom', lambda m: A.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)), 50)
n.create_subscription(JointState, '/autodrive/roboracer_1/left_encoder', lambda m: EL.append((time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.position[0] if m.position else float('nan'))), 50)
n.create_subscription(JointState, '/autodrive/roboracer_1/right_encoder', lambda m: ER.append((time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.position[0] if m.position else float('nan'))), 50)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.005)
G, A, EL, ER = map(np.array, (G, A, EL, ER))
gstep = np.hypot(np.diff(G[:, 1]), np.diff(G[:, 2]))
tele = np.where(gstep > 0.5)[0]
bounds = [G[0, 0]] + [G[i + 1, 0] for i in tele] + [G[-1, 0]]
print(f'GT samples {len(G)}, teleports {len(tele)}')
tot = {'gt': 0, 'gt_twist': 0, 'adapter_pose': 0, 'enc_L': 0, 'enc_R': 0}
def seg_len(arr, a, b, cols=(1, 2)):
    m = (arr[:, 0] > a + 0.3) & (arr[:, 0] < b - 0.3)
    s = arr[m]
    return np.hypot(np.diff(s[:, cols[0]]), np.diff(s[:, cols[1]])).sum() if len(s) > 2 else 0.0
for a, b in zip(bounds[:-1], bounds[1:]):
    if b - a < 1.5:
        continue
    tot['gt'] += seg_len(G, a, b)
    mg = (G[:, 0] > a + 0.3) & (G[:, 0] < b - 0.3); s = G[mg]
    if len(s) > 2: tot['gt_twist'] += np.sum(np.abs(s[1:, 3]) * np.diff(s[:, 0]))
    tot['adapter_pose'] += seg_len(A, a, b)
    for key, E in (('enc_L', EL), ('enc_R', ER)):
        me = (E[:, 0] > a + 0.3) & (E[:, 0] < b - 0.3); e = E[me]
        if len(e) > 2:
            d = np.diff(e[:, 2]); d = np.arctan2(np.sin(d), np.cos(d))
            tot[key] += np.abs(d).sum() * R
print('distance over teleport-free segments (m):')
for k, v in tot.items():
    print(f'  {k:13s} {v:7.2f}   ratio to GT {v / tot["gt"] if tot["gt"] else float("nan"):.3f}')
# raw encoder angle delta per message: is the angle wrapped / quantized?
d = np.diff(EL[:, 2]); print(f'encoder L: angle range {np.nanmin(EL[:,2]):.2f}..{np.nanmax(EL[:,2]):.2f}, per-msg delta p50 {np.median(np.abs(d)):.4f} rad, max {np.nanmax(np.abs(d)):.3f}')
# stamp bunching: messages with stamp gap < 3 ms (arrived in a burst)
sg = np.diff(EL[:, 1]) * 1000
print(f'encoder stamp gaps (ms): p1 {np.percentile(sg,1):.2f} p50 {np.percentile(sg,50):.1f} p99 {np.percentile(sg,99):.1f}; bursts (<3 ms): {(sg<3).mean()*100:.1f}%')
# what an ideal radius would be
if tot['enc_L'] and tot['gt']:
    print(f'implied wheel radius from encoders vs GT: {R * tot["gt"] / ((tot["enc_L"] + tot["enc_R"]) / 2):.4f} m (adapter uses {R})')
