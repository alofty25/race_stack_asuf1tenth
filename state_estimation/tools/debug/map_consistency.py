#!/usr/bin/env python3
"""Map consistency check (debug use of ground truth).
Accumulates lidar hits placed with the simulator's ground-truth pose (true wall geometry, world frame),
then finds the best rigid (and similarity) alignment to the occupied cells of the race-stack map and
reports how far true walls are from map walls. Small residual => map is accurate; large/structured
residual => map is wrong (distorted, scaled, or missing walls).
usage: map_consistency.py MAP_YAML [seconds]"""
import math, os, sys, time
import numpy as np, yaml
from PIL import Image
from scipy.spatial import cKDTree
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf_transformations import euler_from_quaternion

ymlp = sys.argv[1]; DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
meta = yaml.safe_load(open(ymlp))
img = np.array(Image.open(os.path.join(os.path.dirname(ymlp), meta['image'])).convert('L')).astype(float) / 255.0
if meta.get('negate', 0): img = 1 - img
occ = (1 - img) > meta.get('occupied_thresh', 0.65)
free = (1 - img) < meta.get('free_thresh', 0.25)
# use only wall EDGES (occupied cells touching free space); the map's outside is filled as occupied
from scipy.ndimage import binary_dilation
edge = occ & binary_dilation(free, iterations=1)
print(f'occupied {occ.mean()*100:.0f}% of pixels, free {free.mean()*100:.0f}%, wall-edge cells {edge.sum()}')
res = meta['resolution']; ox, oy = meta['origin'][0], meta['origin'][1]; H, W = occ.shape
rr, cc = np.nonzero(edge)
M = np.c_[ox + (cc + 0.5) * res, oy + (H - 1 - rr + 0.5) * res]       # occupied cell centres (map frame)
mtree = cKDTree(M)
print(f'map {os.path.basename(ymlp)}: {W}x{H} @ {res} m, occupied cells {len(M)}, extent x {M[:,0].min():.1f}..{M[:,0].max():.1f} y {M[:,1].min():.1f}..{M[:,1].max():.1f}')

LID_X = 0.2733  # lidar offset from rear axle (bridge TF)
rclpy.init(); n = Node('map_consistency'); gt = [None]; P = []; last = [0.0]
def gt_cb(m):
    q = m.pose.pose.orientation
    gt[0] = (time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, euler_from_quaternion([q.x, q.y, q.z, q.w])[2])
def scan_cb(m):
    if gt[0] is None or time.monotonic() - last[0] < 0.2 or time.monotonic() - gt[0][0] > 0.05: return
    last[0] = time.monotonic()
    _, x, y, h = gt[0]
    r = np.asarray(m.ranges); a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.1) & (r < 6.0)
    px = LID_X + r[ok] * np.cos(a[ok]); py = r[ok] * np.sin(a[ok])
    c, s = math.cos(h), math.sin(h)
    P.append(np.c_[x + c * px - s * py, y + s * px + c * py])
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', gt_cb, 50)
n.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar', scan_cb, 20)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.005)
P = np.vstack(P)
# voxel-downsample true wall points to 5 cm
k = np.unique(np.round(P / 0.05).astype(int), axis=0); P = k * 0.05
print(f'true wall points (5 cm voxels): {len(P)}, extent x {np.ptp(P[:,0]):.1f} m, y {np.ptp(P[:,1]):.1f} m')

def align(src, R, t, s=1.0, iters=40, sim=False):
    for _ in range(iters):
        p = s * src @ R.T + t
        d, idx = mtree.query(p)
        m = d < max(0.15, np.percentile(d, 70))
        a, b = src[m], M[idx[m]]
        ca, cb = a.mean(0), b.mean(0); A0, B0 = a - ca, b - cb
        U, S, Vt = np.linalg.svd(A0.T @ B0)
        D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
        R = Vt.T @ D @ U.T
        if sim: s = np.trace(np.diag(S) @ D) / (A0 ** 2).sum()
        t = cb - s * R @ ca
    d, _ = mtree.query(s * src @ R.T + t)
    return R, t, s, d

best = None
Pc = P - P.mean(0)
for deg in range(0, 360, 10):
    th = math.radians(deg); R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    for dx in (-1.5, 0, 1.5):
        for dy in (-1.5, 0, 1.5):
            t = M.mean(0) - R @ P.mean(0) + np.array([dx, dy])
            R1, t1, s1, d = align(P, R, t, iters=12)
            sc = np.median(d)
            if best is None or sc < best[0]: best = (sc, R1, t1)
_, R, t = best
R, t, s, d = align(P, R, t, iters=60)
print(f'\nrigid fit: rotation {math.degrees(math.atan2(R[1,0],R[0,0])):.2f} deg, translation ({t[0]:.2f}, {t[1]:.2f})')
print(f'  true-wall -> map-wall distance: median {np.median(d)*100:.1f} cm, p75 {np.percentile(d,75)*100:.1f} cm, p90 {np.percentile(d,90)*100:.1f} cm, p95 {np.percentile(d,95)*100:.1f} cm')
print(f'  share of true wall points within 10 cm of a map wall: {(d<0.10).mean()*100:.1f}%, beyond 30 cm: {(d>0.30).mean()*100:.1f}%')
Rs, ts, ss, ds = align(P, R, t, iters=60, sim=True)
print(f'similarity fit: scale {ss:.4f}, median {np.median(ds)*100:.1f} cm, p90 {np.percentile(ds,90)*100:.1f} cm, within 10 cm {(ds<0.10).mean()*100:.1f}%')
# where is it bad? split true wall points into a coarse grid and report worst cells
g = np.floor((P - P.min(0)) / 2.0).astype(int); keys = {}
for key, dd in zip(map(tuple, g), d): keys.setdefault(key, []).append(dd)
worst = sorted(((np.median(v), k, len(v)) for k, v in keys.items() if len(v) > 30), reverse=True)[:6]
print('worst 2x2 m regions (world-frame cell index, median error):', ', '.join(f'{k}:{m*100:.0f}cm' for m, k, _ in worst))
np.savez('/tmp/map_consistency_last.npz', P=P, R=R, t=t, d=d)
