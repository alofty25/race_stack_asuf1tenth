#!/usr/bin/env python3
"""Heading check over teleport-free segments (debug use of ground truth):
total |heading change| of GT vs adapter kinematic odom (/odom pose yaw) vs EKF (/early_fusion/odom)
vs integrated IMU gyro. Also fits effective wheelbase from GT positions (not GT twist) and steering
feedback, and reports EKF yaw error relative to GT.
usage: yaw_check.py [seconds]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from tf_transformations import euler_from_quaternion

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
def yaw(q): return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
def unwrap(a): return np.unwrap(np.asarray(a))
rclpy.init(); n = Node('yaw_check')
G, A, E, I, S = [], [], [], [], []
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: G.append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 50)
n.create_subscription(Odometry, '/odom', lambda m: A.append((time.monotonic(), yaw(m.pose.pose.orientation))), 50)
n.create_subscription(Odometry, '/early_fusion/odom', lambda m: E.append((time.monotonic(), yaw(m.pose.pose.orientation))), 50)
n.create_subscription(Imu, '/autodrive/roboracer_1/imu', lambda m: I.append((time.monotonic(), m.angular_velocity.z)), 50)
n.create_subscription(Float32, '/autodrive/roboracer_1/steering', lambda m: S.append((time.monotonic(), m.data)), 50)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.005)
G, A, E, I, S = map(np.array, (G, A, E, I, S))
step = np.hypot(np.diff(G[:, 1]), np.diff(G[:, 2])); tele = np.where(step > 0.5)[0]
bounds = [G[0, 0]] + [G[i + 1, 0] for i in tele] + [G[-1, 0]]
tot = dict(gt=0.0, adapter=0.0, ekf=0.0, imu=0.0); net = []
Ls = []
for a, b in zip(bounds[:-1], bounds[1:]):
    if b - a < 2.0: continue
    def seg(arr): m = (arr[:, 0] > a + 0.3) & (arr[:, 0] < b - 0.3); return arr[m]
    g, ad, ek, im = seg(G), seg(A), seg(E), seg(I)
    if min(len(g), len(ad), len(ek), len(im)) < 5: continue
    gy, ay, ey = unwrap(g[:, 3]), unwrap(ad[:, 1]), unwrap(ek[:, 1])
    iy = np.concatenate([[0], np.cumsum(im[1:, 1] * np.diff(im[:, 0]))])
    tot['gt'] += np.abs(np.diff(gy)).sum(); tot['adapter'] += np.abs(np.diff(ay)).sum()
    tot['ekf'] += np.abs(np.diff(ey)).sum(); tot['imu'] += np.abs(np.diff(iy)).sum()
    net.append((gy[-1] - gy[0], ay[-1] - ay[0], ey[-1] - ey[0], iy[-1] - iy[0]))
    # effective wheelbase from GT position-derived speed and GT yaw rate
    tg = g[:, 0]; v = np.hypot(np.gradient(g[:, 1], tg), np.gradient(g[:, 2], tg)); wz = np.gradient(gy, tg)
    d = np.interp(tg, S[:, 0], S[:, 1]) if len(S) else np.zeros_like(tg)
    ok = (np.abs(wz) > 0.3) & (np.abs(d) > 0.05) & (v > 0.4)
    Ls += list(v[ok] * np.tan(d[ok]) / wz[ok])
print(f'teleports {len(tele)}; total |heading change| over clean segments (deg):')
for k, vv in tot.items():
    print(f'  {k:8s} {math.degrees(vv):8.1f}   ratio to GT {vv / tot["gt"] if tot["gt"] else float("nan"):.3f}')
N = np.degrees(np.array(net))
if len(N):
    print(f'net heading change error per segment (deg), median |.|: adapter {np.median(np.abs(N[:,1]-N[:,0])):.1f}, '
          f'ekf {np.median(np.abs(N[:,2]-N[:,0])):.1f}, imu {np.median(np.abs(N[:,3]-N[:,0])):.1f}  (segments={len(N)})')
if Ls:
    Ls = np.array(Ls); Ls = Ls[(Ls > 0) & (Ls < 2)]
    print(f'effective wheelbase (GT positions + steering feedback): median {np.median(Ls):.3f} m, IQR {np.percentile(Ls,25):.3f}-{np.percentile(Ls,75):.3f} (adapter 0.324)')
