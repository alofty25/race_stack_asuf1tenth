#!/usr/bin/env python3
"""Scale / time-base consistency check (debug use of ground truth).
1) lidar-only odometry: 2D point-to-point ICP between scans ~0.1 s apart, summed over teleport-free
   segments, vs GT position distance and wheel-encoder distance -> are lidar meters == pose meters?
   Also rotation: ICP heading change vs GT heading change vs integrated IMU gyro.
2) time base: simulator lap_time increase vs wall clock -> real-time factor.
usage: scale_check.py [seconds]"""
import math, sys, time
import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu, JointState
from std_msgs.msg import Float32
from tf_transformations import euler_from_quaternion

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 45.0
def yaw(q): return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
rclpy.init(); n = Node('scale_check')
SC, G, I, EL, LT = [], [], [], [], []
def scan_cb(m):
    r = np.asarray(m.ranges); a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.1) & (r < m.range_max - 0.05)
    SC.append((time.monotonic(), np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]))
n.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar', scan_cb, 20)
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: G.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 50)
n.create_subscription(Imu, '/autodrive/roboracer_1/imu', lambda m: I.append((time.monotonic(), m.angular_velocity.z)), 50)
n.create_subscription(JointState, '/autodrive/roboracer_1/left_encoder', lambda m: EL.append((time.monotonic(), m.position[0])), 50)
n.create_subscription(Float32, '/autodrive/roboracer_1/lap_time', lambda m: LT.append((time.monotonic(), m.data)), 50)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.005)
G, I, EL, LT = map(np.array, (G, I, EL, LT))

def icp(src, dst, iters=30):
    R = np.eye(2); t = np.zeros(2); tree = cKDTree(dst)
    for _ in range(iters):
        p = src @ R.T + t
        d, idx = tree.query(p)
        m = d < max(0.3, np.percentile(d, 80))
        if m.sum() < 30: break
        a, b = p[m], dst[idx[m]]
        ca, cb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
        dR = Vt.T @ U.T
        if np.linalg.det(dR) < 0: Vt[1] *= -1; dR = Vt.T @ U.T
        R = dR @ R; t = dR @ t + (cb - dR @ ca)
    return R, t, np.median(d)

step = np.hypot(np.diff(G[:, 1]), np.diff(G[:, 2])); tele_t = G[np.where(step > 0.5)[0] + 1, 0]
K = 4  # scan stride (~0.08 s)
lid_d = lid_r = gt_d = gt_r = enc_d = imu_r = 0.0; used = 0
for i in range(0, len(SC) - K, K):
    ta, pa = SC[i]; tb, pb = SC[i + K]
    if np.any((tele_t > ta - 0.1) & (tele_t < tb + 0.1)) or len(pa) < 100 or len(pb) < 100: continue
    # ICP: pose of scan b in frame a  ==> transform pb into pa frame
    R, t, res = icp(pb, pa)
    if res > 0.05: continue
    lid_d += np.linalg.norm(t); lid_r += abs(math.atan2(R[1, 0], R[0, 0]))
    xa, ya, ha = [np.interp(ta, G[:, 0], G[:, c]) for c in (1, 2, 3)]
    xb, yb, hb = [np.interp(tb, G[:, 0], G[:, c]) for c in (1, 2, 3)]
    gt_d += math.hypot(xb - xa, yb - ya); gt_r += abs(math.atan2(math.sin(hb - ha), math.cos(hb - ha)))
    ea, eb = np.interp(ta, EL[:, 0], EL[:, 1]), np.interp(tb, EL[:, 0], EL[:, 1]); enc_d += abs(eb - ea) * 0.0606
    mi = (I[:, 0] >= ta) & (I[:, 0] <= tb); imu_r += abs(np.sum(I[mi, 1]) * (tb - ta) / max(mi.sum(), 1))
    used += 1
print(f'scan pairs used: {used}')
print(f'translation  lidar-ICP {lid_d:7.2f} m | GT pose {gt_d:7.2f} m | encoders {enc_d:7.2f} m  -> lidar/GT {lid_d/gt_d:.3f}, encoder/GT {enc_d/gt_d:.3f}')
print(f'rotation     lidar-ICP {math.degrees(lid_r):7.1f} deg | GT pose {math.degrees(gt_r):7.1f} deg | IMU {math.degrees(imu_r):7.1f} deg -> lidar/GT {lid_r/gt_r:.3f}, IMU/GT {imu_r/gt_r:.3f}')
if len(LT) > 10:
    d = np.diff(LT[:, 1]); w = np.diff(LT[:, 0]); ok = d > 0  # skip lap resets
    print(f'time base: sim lap_time advanced {d[ok].sum():.1f} s over {w[ok].sum():.1f} s wall -> real-time factor {d[ok].sum()/w[ok].sum():.3f}')
