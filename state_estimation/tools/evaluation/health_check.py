#!/usr/bin/env python3
"""Debug (uses ground truth): is the SynPF health score discriminative? Computes map agreement of the
current scan at the GT pose (via world->map calibration), at SynPF's pose, and at random free poses.
usage: health_check.py THETA_DEG TX TY"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
import range_libc
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from tf_transformations import euler_from_quaternion

th, TX, TY = math.radians(float(sys.argv[1])), float(sys.argv[2]), float(sys.argv[3])
rclpy.init(); n = Node('health_check'); tf = Buffer(); TransformListener(tf, n)
S = {}
n.create_subscription(OccupancyGrid, '/map', lambda m: S.setdefault('map', m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(LaserScan, '/scan', lambda m: S.__setitem__('scan', m), 5)
def gt_cb(m):
    q = m.pose.pose.orientation; p = m.pose.pose.position
    S['gt'] = np.array([TX + math.cos(th) * p.x - math.sin(th) * p.y, TY + math.sin(th) * p.x + math.cos(th) * p.y,
                        euler_from_quaternion([q.x, q.y, q.z, q.w])[2] + th])
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', gt_cb, 10)
t0 = time.monotonic()
while time.monotonic() - t0 < 4 or not all(k in S for k in ('map', 'scan', 'gt')): rclpy.spin_once(n, timeout_sec=0.05)
m = S['map']; rm = range_libc.PyGiantLUTCast(range_libc.PyOMap(m), int(10.0 / m.info.resolution), 150)
lt = tf.lookup_transform('base_link', 'laser', Time()); off = np.array([lt.transform.translation.x, lt.transform.translation.y])
tb = tf.lookup_transform('map', 'base_link', Time()); q = tb.transform.rotation
pf = np.array([tb.transform.translation.x, tb.transform.translation.y, euler_from_quaternion([q.x, q.y, q.z, q.w])[2]])
sc = S['scan']; r = np.asarray(sc.ranges, dtype=np.float32); r[~np.isfinite(r)] = 10.0
ang = sc.angle_min + np.arange(len(r)) * sc.angle_increment
idx = np.linspace(0, len(r) - 1, 120).astype(int)
def health(p, sign=1.0):
    q = np.zeros((len(idx), 3), dtype=np.float32)
    q[:, 0] = p[0] + math.cos(p[2]) * off[0] - math.sin(p[2]) * off[1]
    q[:, 1] = p[1] + math.sin(p[2]) * off[0] + math.cos(p[2]) * off[1]
    q[:, 2] = p[2] + sign * ang[idx]
    pred = np.zeros(len(idx), dtype=np.float32); rm.calc_range_many(q, pred)
    o = r[idx]; v = o < 9.95
    return float(np.mean(np.abs(pred[v] - o[v]) < 0.25)), float(np.median(np.abs(pred[v] - o[v])))
print(f'scan: {len(r)} beams, angle_min {math.degrees(sc.angle_min):.1f} deg, inc {math.degrees(sc.angle_increment):.3f} deg, frame {sc.header.frame_id}; laser offset {off}')
print(f'GT pose (map frame)   {S["gt"].round(2)}  health {health(S["gt"])}  | mirrored beam angles: {health(S["gt"], -1.0)}')
print(f'SynPF pose            {pf.round(2)}  health {health(pf)}')
print(f'distance SynPF-GT {math.hypot(*(pf[:2] - S["gt"][:2])):.2f} m, heading diff {math.degrees(math.atan2(math.sin(pf[2]-S["gt"][2]), math.cos(pf[2]-S["gt"][2]))):.1f} deg')
grid = np.array(m.data).reshape(m.info.height, m.info.width); fr = np.argwhere(grid == 0)
rng = np.random.default_rng(0); hs = []
for k in rng.choice(len(fr), 300):
    y, x = fr[k]; p = np.array([m.info.origin.position.x + (x + .5) * m.info.resolution, m.info.origin.position.y + (y + .5) * m.info.resolution, rng.uniform(-np.pi, np.pi)])
    hs.append(health(p)[0])
hs = np.array(hs)
print(f'random free poses: health median {np.median(hs):.2f}, p90 {np.percentile(hs, 90):.2f}, p99 {np.percentile(hs, 99):.2f}, max {hs.max():.2f}')
