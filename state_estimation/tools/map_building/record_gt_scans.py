#!/usr/bin/env python3
"""OFFLINE / PRACTICE ONLY (reads simulator ground truth): record raw lidar scans paired with the
simulator's ground-truth pose, as input for build_gt_map.py.
The bridge publishes odom and lidar from the same simulator frame, so each scan is paired with the
ground-truth message whose header stamp is closest (normally < 1 ms apart).
usage: record_gt_scans.py OUT.npz [seconds]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf_transformations import euler_from_quaternion

out = sys.argv[1]; DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
rclpy.init(); n = Node('record_gt_scans')
gts = []          # (stamp, x, y, yaw)
scans = []        # (stamp, ranges)
meta = {}
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
def gt_cb(m):
    q = m.pose.pose.orientation
    gts.append((st(m.header), m.pose.pose.position.x, m.pose.pose.position.y,
                euler_from_quaternion([q.x, q.y, q.z, q.w])[2]))
def scan_cb(m):
    if not meta:
        meta.update(angle_min=m.angle_min, angle_increment=m.angle_increment, range_max=m.range_max, n=len(m.ranges))
    if len(m.ranges) == meta['n']:
        scans.append((st(m.header), np.asarray(m.ranges, dtype=np.float32)))
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', gt_cb, 200)
n.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar', scan_cb, 200)
t0 = time.monotonic(); last = t0
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.005)
    if time.monotonic() - last > 10:
        last = time.monotonic(); print(f'{last - t0:.0f}s: {len(scans)} scans, {len(gts)} poses', flush=True)
G = np.array(gts); S_t = np.array([s[0] for s in scans])
idx = np.clip(np.searchsorted(G[:, 0], S_t), 1, len(G) - 1)
idx = np.where(np.abs(G[idx - 1, 0] - S_t) < np.abs(G[idx, 0] - S_t), idx - 1, idx)
dt = np.abs(G[idx, 0] - S_t); ok = dt < 0.005
print(f'paired {ok.sum()}/{len(scans)} scans (stamp gap median {np.median(dt)*1e3:.2f} ms, max kept 5 ms)')
np.savez_compressed(out, pose=G[idx[ok], 1:], ranges=np.stack([s[1] for s in scans])[ok], stamp=S_t[ok],
                    angle_min=meta['angle_min'], angle_increment=meta['angle_increment'], range_max=meta['range_max'])
print('saved', out)
