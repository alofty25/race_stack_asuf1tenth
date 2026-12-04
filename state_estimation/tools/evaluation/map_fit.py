#!/usr/bin/env python3
"""Record AutoDRIVE ground-truth path, then check how well a world->map transform puts it
on free cells of the race-stack occupancy map; also search for the best transform.
argv: map_yaml theta_deg tx ty [record_seconds]"""
import math, sys, time, os
import numpy as np, yaml
from PIL import Image

ymlp, th0, tx0, ty0 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
DUR = float(sys.argv[5]) if len(sys.argv) > 5 else 60.0
meta = yaml.safe_load(open(ymlp))
img = np.array(Image.open(os.path.join(os.path.dirname(ymlp), meta['image'])).convert('L')).astype(float) / 255.0
if meta.get('negate', 0): img = 1 - img
occ = 1 - img  # occupancy probability
free = occ < meta.get('free_thresh', 0.25)
res = meta['resolution']; ox, oy = meta['origin'][0], meta['origin'][1]
H, W = free.shape
from scipy.ndimage import distance_transform_edt
dist_wall = distance_transform_edt(free) * res  # distance to nearest non-free cell (m)

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('map_fit'); pts = []
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: pts.append((m.pose.pose.position.x, m.pose.pose.position.y)), 10)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.05)
P = np.array(pts)[::5]
print(f'gt points={len(P)} span x {np.ptp(P[:,0]):.1f} y {np.ptp(P[:,1]):.1f}')

def score(th, tx, ty):
    c, s = math.cos(th), math.sin(th)
    mx = tx + c * P[:, 0] - s * P[:, 1]; my = ty + s * P[:, 0] + c * P[:, 1]
    col = ((mx - ox) / res).astype(int); row = (H - 1 - (my - oy) / res).astype(int)
    ok = (col >= 0) & (col < W) & (row >= 0) & (row < H)
    d = np.zeros(len(P)); d[ok] = dist_wall[row[ok], col[ok]]
    return (d > 0).mean(), d.mean()

f, d = score(math.radians(th0), tx0, ty0)
print(f'seeder calib: on-free={f*100:.1f}%  mean clearance={d:.3f} m')
best = (f, d, th0, tx0, ty0)
for dth in np.arange(-15, 15.1, 1.0):
    for dx in np.arange(-6, 6.01, 0.25):
        for dy in np.arange(-6, 6.01, 0.25):
            fs, ds = score(math.radians(th0 + dth), tx0 + dx, ty0 + dy)
            if (fs, ds) > best[:2]: best = (fs, ds, th0 + dth, tx0 + dx, ty0 + dy)
# refine
f, d, th, tx, ty = best
for dth in np.arange(-1, 1.01, 0.1):
    for dx in np.arange(-0.3, 0.31, 0.05):
        for dy in np.arange(-0.3, 0.31, 0.05):
            fs, ds = score(math.radians(th + dth), tx + dx, ty + dy)
            if (fs, ds) > best[:2]: best = (fs, ds, th + dth, tx + dx, ty + dy)
f, d, th, tx, ty = best
print(f'best fit:     on-free={f*100:.1f}%  mean clearance={d:.3f} m  theta={th:.2f} tx={tx:.3f} ty={ty:.3f}')
print(f'offset vs seeder: dtheta={th-th0:.2f} deg, dxy=({tx-tx0:.2f},{ty-ty0:.2f}) = {math.hypot(tx-tx0,ty-ty0):.2f} m')
